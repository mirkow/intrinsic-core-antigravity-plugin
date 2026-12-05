#!/usr/bin/env python3
"""Offline unit tests for skills/intrinsic-digital-twin/scripts/digital_twin_builder.py."""

from __future__ import annotations

import json
import math
import pathlib
import subprocess
import sys
import tempfile
import unittest
from xml.etree import ElementTree as ET

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPT_DIR = REPO_ROOT / "skills" / "intrinsic-digital-twin" / "scripts"
sys.path.insert(0, str(SCRIPT_DIR))

import digital_twin_builder as dtb  # noqa: E402


def _make_valid_manifest(modality: str = "user_photos") -> dict:
  manifest: dict = {
      "workcell_name": "ur5e_test_cell",
      "modality": modality,
      "robot_base_keepout": {
          "center_xy": [0.0, 0.0],
          "radius_m": 0.10,
          "z_min_m": 0.005,
          "z_max_m": 0.35,
      },
      "objects": [
          {
              "name": "worktable",
              "category": "static_environment",
              "shape": "box",
              "size_xyz": [1.20, 0.80, 0.05],
              "pose_in_root": {
                  "position": [0.0, 0.25, -0.025],
                  "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
              },
              "static": True,
              "padding_m": 0.0,
          },
          {
              "name": "bench_vise",
              "category": "fixture",
              "shape": "box",
              "size_xyz": [0.16, 0.22, 0.11],
              "pose_in_root": {
                  "position": [0.30, 0.35, 0.055],
                  "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
              },
              "static": True,
              "mass_kg": 6.5,
          },
          {
              "name": "parts_bin",
              "category": "fixture",
              "shape": "cylinder",
              "radius_m": 0.08,
              "length_m": 0.12,
              "pose_in_root": {
                  "position": [-0.30, 0.35, 0.06],
                  "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
              },
              "static": True,
          },
          {
              "name": "bracket_part",
              "category": "workpiece",
              "shape": "box",
              "size_xyz": [0.08, 0.05, 0.03],
              "pose_in_root": {
                  "position": [0.30, 0.35, 0.125],
                  "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
              },
              "static": False,
              "mass_kg": 0.25,
          },
      ],
      "frames": [
          {
              "name": "table_datum",
              "parent": "root",
              "pose_in_parent": {
                  "position": [0.0, 0.35, 0.0],
                  "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
              },
          },
          {
              "name": "vise_nest",
              "parent": "bench_vise",
              "pose_in_parent": {
                  "position": [0.0, 0.0, 0.055],
                  "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
              },
          },
      ],
  }
  if modality == "user_photos":
    manifest["scale_anchor"] = "Tape measure: 1.20m x 0.80m optical table, UR5e base at (0,0,0)"
  return manifest


class TestDigitalTwinBuilder(unittest.TestCase):

  def test_plan_wrist_scan_poses_and_look_at(self) -> None:
    plan = dtb.plan_wrist_scan_poses(
        [-0.2, 0.2, 0.2, 0.6, 0.0, 0.2],
        radius_m=0.45,
        elevations_deg=[45.0, 90.0],
        azimuths=4,
        min_safe_z_m=0.15,
        max_reach_m=1.10,
        flange_t_camera=((0.0, 0.05, 0.04), (0.0, 0.0, 0.0, 1.0)),
    )
    self.assertEqual(plan["roi_center_xyz"], [0.0, 0.4, 0.1])
    # 4 azimuths at 45 deg + 1 zenith at 90 deg = 5 reachable viewpoints
    self.assertEqual(plan["reachable_count"], 5)
    self.assertEqual(plan["skipped_count"], 0)
    center = plan["roi_center_xyz"]
    for vp in plan["viewpoints"]:
      self.assertIn("flange_pose_in_root", vp)
      cam_pos = vp["camera_pose_in_root"]["position"]
      cam_q = vp["camera_pose_in_root"]["quaternion_xyzw"]
      self.assertGreaterEqual(cam_pos[2], 0.15)
      # Camera optical +Z must point directly toward ROI center
      rot = dtb.quat_to_rotmat_xyzw(cam_q)
      z_axis = (rot[0][2], rot[1][2], rot[2][2])
      to_center = dtb._normalize3([center[i] - cam_pos[i] for i in range(3)])
      self.assertAlmostEqual(dtb._dot3(z_axis, to_center), 1.0, places=5)

  def test_backproject_rgbd_samples_with_outlier_trim(self) -> None:
    # Camera at (0.3, 0.4, 0.8) looking straight down at (0.3, 0.4, 0.0)
    cam_pos = (0.3, 0.4, 0.8)
    cam_q = dtb.look_at_optical_frame(cam_pos, (0.3, 0.4, 0.0))
    intr = {"fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0}

    # Build 12 samples on a 0.2m x 0.2m box top at Z=0.2 (depth=0.6m) + 1 flying pixel outlier
    samples = []
    for du in (-60.0, 0.0, 60.0):
      for dv in (-60.0, 0.0, 60.0):
        samples.append({"u": 320.0 + du, "v": 240.0 + dv, "depth_m": 0.60})
    samples.append({"u": 320.0, "v": 240.0, "depth_m": 0.60})
    # Add invalid depth (0.0) and a flying outlier at depth 1.8m
    samples.append({"u": 320.0, "v": 240.0, "depth_m": 0.0})
    samples.append({"u": 320.0, "v": 240.0, "depth_m": 1.80})

    res = dtb.backproject_rgbd_samples(
        intr, cam_pos, cam_q, samples, outlier_trim_fraction=0.10
    )
    self.assertEqual(res["valid_sample_count"], 11)
    self.assertEqual(res["rejected_sample_count"], 1)
    # Outlier at z = -1.0m should be trimmed away, leaving z ≈ 0.20m
    self.assertAlmostEqual(res["center_xyz"][0], 0.30, places=3)
    self.assertAlmostEqual(res["center_xyz"][1], 0.40, places=3)
    self.assertAlmostEqual(res["center_xyz"][2], 0.20, places=3)
    self.assertAlmostEqual(res["size_xyz"][0], 0.12, places=3)
    self.assertAlmostEqual(res["size_xyz"][1], 0.12, places=3)

  def test_triangulate_multi_view_point_exact(self) -> None:
    target = (0.28, 0.36, 0.14)
    intr = {"fx": 620.0, "fy": 620.0, "cx": 320.0, "cy": 240.0}
    cam_positions = [
        (0.05, 0.05, 0.65),
        (0.55, 0.10, 0.60),
        (0.25, 0.70, 0.58),
    ]
    observations = []
    for idx, cpos in enumerate(cam_positions):
      # Point slightly off target so pixel is not trivially at (cx, cy)
      aim = (target[0] + 0.03 * (idx - 1), target[1] - 0.02, target[2])
      cq = dtb.look_at_optical_frame(cpos, aim)
      inv_p, inv_q = dtb.invert_pose(cpos, cq)
      p_cam = dtb.transform_point(inv_p, inv_q, target)
      u = intr["fx"] * (p_cam[0] / p_cam[2]) + intr["cx"]
      v = intr["fy"] * (p_cam[1] / p_cam[2]) + intr["cy"]
      observations.append({
          "view_id": f"v{idx}",
          "intrinsics": intr,
          "root_t_camera": {"position": list(cpos), "quaternion_xyzw": list(cq)},
          "pixel_uv": [u, v],
      })

    res = dtb.triangulate_multi_view_point(observations)
    for i in range(3):
      self.assertAlmostEqual(res["point_in_root"][i], target[i], places=5)
    self.assertLess(res["rms_reprojection_error_px"], 1e-4)
    self.assertLess(res["max_ray_distance_m"], 1e-5)

  def test_audit_catches_mm_units_bad_quat_base_overlap_and_missing_anchor(self) -> None:
    bad = _make_valid_manifest("user_photos")
    del bad["scale_anchor"]
    bad["objects"][1]["size_xyz"] = [160.0, 220.0, 110.0]  # Millimeters!
    bad["objects"][1]["pose_in_root"]["quaternion_xyzw"] = [0.0, 0.0, 0.0, 2.0]  # Non-unit
    # Place obstacle right over robot base cylinder (0, 0, 0.1)
    bad["objects"][2]["pose_in_root"]["position"] = [0.0, 0.0, 0.10]

    report = dtb.audit_scene_manifest(bad)
    self.assertFalse(report.ok)
    joined = "\n".join(report.errors)
    self.assertIn("scale_anchor", joined)
    self.assertIn("Large volume mesh detected", joined)
    self.assertIn("not unit-normalized", joined)
    self.assertIn("robot_base_keepout", joined)

  def test_build_digital_twin_bundle_end_to_end(self) -> None:
    manifest = _make_valid_manifest("user_photos")
    with tempfile.TemporaryDirectory() as tmp:
      summary = dtb.build_digital_twin_bundle(manifest, tmp)
      self.assertTrue(summary["audit_ok"])
      self.assertEqual(len(summary["objects"]), 4)
      self.assertEqual(summary["frame_count"], 2)

      # Verify fixture received default +0.025m user_photos padding, workpiece got 0.0m
      by_name = {o["name"]: o for o in summary["objects"]}
      self.assertAlmostEqual(by_name["bench_vise"]["effective_padding_m"], 0.025)
      self.assertAlmostEqual(by_name["worktable"]["effective_padding_m"], 0.0)
      self.assertAlmostEqual(by_name["bracket_part"]["effective_padding_m"], 0.0)

      # Parse generated bench_vise SDF XML and verify root link pose == identity & padded box size
      vise_sdf = pathlib.Path(by_name["bench_vise"]["sdf_path"])
      root = ET.parse(vise_sdf).getroot()
      link_pose = root.find(".//link/pose")
      self.assertIsNotNone(link_pose)
      self.assertEqual(link_pose.text.strip(), "0 0 0 0 0 0")
      col_size = root.find(".//collision/geometry/box/size")
      self.assertIsNotNone(col_size)
      sx, sy, sz = [float(v) for v in col_size.text.split()]
      # Original [0.16, 0.22, 0.11] + 2 * 0.025 = [0.21, 0.27, 0.16]
      self.assertAlmostEqual(sx, 0.21, places=5)
      self.assertAlmostEqual(sy, 0.27, places=5)
      self.assertAlmostEqual(sz, 0.16, places=5)

      # Verify generated ASCII STL has 12 facets for box and 96 facets for 24-seg cylinder
      vise_stl = pathlib.Path(by_name["bench_vise"]["visual_mesh_path"]).read_text(encoding="utf-8")
      self.assertEqual(vise_stl.count("endfacet"), 12)
      bin_stl = pathlib.Path(by_name["parts_bin"]["visual_mesh_path"]).read_text(encoding="utf-8")
      self.assertEqual(bin_stl.count("endfacet"), 96)

      # Verify digital_twin.updates.pbtxt contains all objects and frames
      pbtxt = pathlib.Path(summary["updates_pbtxt"]).read_text(encoding="utf-8")
      self.assertIn('object_name: "bench_vise"', pbtxt)
      self.assertIn('new_frame_name: "table_datum"', pbtxt)
      self.assertIn('new_frame_name: "vise_nest"', pbtxt)

  def test_cli_smoke_plan_audit_and_build(self) -> None:
    script = str(SCRIPT_DIR / "digital_twin_builder.py")
    proc_scan = subprocess.run(
        [sys.executable, script, "plan-scan", "--roi", "-0.2", "0.2", "0.2", "0.6", "0.0", "0.2"],
        capture_output=True,
        text=True,
        check=True,
    )
    scan_data = json.loads(proc_scan.stdout)
    self.assertGreater(scan_data["reachable_count"], 0)

    with tempfile.TemporaryDirectory() as tmp:
      manifest_path = pathlib.Path(tmp) / "scene_manifest.json"
      manifest_path.write_text(json.dumps(_make_valid_manifest("wrist_rgbd")), encoding="utf-8")
      proc_aud = subprocess.run(
          [sys.executable, script, "audit", "--manifest", str(manifest_path)],
          capture_output=True,
          text=True,
          check=True,
      )
      self.assertTrue(json.loads(proc_aud.stdout)["ok"])

      out_dir = pathlib.Path(tmp) / "out_twin"
      proc_bld = subprocess.run(
          [sys.executable, script, "build", "--manifest", str(manifest_path), "--out", str(out_dir)],
          capture_output=True,
          text=True,
          check=True,
      )
      bld_data = json.loads(proc_bld.stdout)
      self.assertEqual(bld_data["modality"], "wrist_rgbd")
      self.assertTrue((out_dir / "digital_twin.updates.pbtxt").is_file())

      preview_path = pathlib.Path(tmp) / "preview.html"
      proc_prv = subprocess.run(
          [sys.executable, script, "preview", "--manifest", str(manifest_path), "--out", str(preview_path)],
          capture_output=True,
          text=True,
          check=True,
      )
      self.assertEqual(json.loads(proc_prv.stdout)["preview_html"], str(preview_path))
      self.assertTrue(preview_path.is_file())

  def test_render_preview_html_resolves_frames_and_inline_constraints(self) -> None:
    manifest = _make_valid_manifest("user_photos")
    html = dtb.render_preview_html(manifest)
    self.assertIn("<!DOCTYPE html>", html)
    self.assertIn("tailwindcss.min.js", html)
    self.assertIn("themechange", html)
    self.assertIn("mirko_table_test_cell" if "mirko" in manifest["workcell_name"] else "ur5e_test_cell", html)
    # Must stay inline-safe (no viewport-relative outer sizing)
    self.assertNotIn("h-screen", html)
    self.assertNotIn("100vh", html)
    # Child frame 'vise_nest' is (0, 0, 0.055) on 'bench_vise' at (0.30, 0.35, 0.055) -> (0.30, 0.35, 0.11)
    payload = dtb._resolve_preview_payload(manifest)
    by_frame = {f["name"]: f["pos"] for f in payload["frames"]}
    self.assertAlmostEqual(by_frame["vise_nest"][0], 0.30, places=5)
    self.assertAlmostEqual(by_frame["vise_nest"][1], 0.35, places=5)
    self.assertAlmostEqual(by_frame["vise_nest"][2], 0.11, places=5)


if __name__ == "__main__":
  unittest.main()
