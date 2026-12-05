#!/usr/bin/env python3
"""Zero-Dependency Digital Twin Builder & Auditor for Intrinsic Core.

Supports the lean 4-step workcell digital twin workflow across all three input
modalities (`wrist_rgbd`, `wrist_rgb`, and `user_photos`) using Python 3.10+
standard library only:
  - `plan-scan`:   Generate reach-checked wrist-camera dome/arc look-at poses.
  - `backproject`: Back-project calibrated RGB-D pixel samples (or SAM 3 mask
                   samples) into metric 3D `root` coordinates and fitted box bounds.
  - `triangulate`: Linear least-squares multi-view ray triangulation from >= 2
                   calibrated wrist RGB views with reprojection error checks.
  - `audit`:       Validate `scene_manifest.json` against Intrinsic Core SI-meter,
                   unit-quaternion, inertia, scale-anchor, and base-clearance rules.
  - `build`:       Emit flat `SceneObject` folders (`.sdf` + `.stl` meshes with
                   modality collision padding and root-entity identity pose),
                   `digital_twin.updates.pbtxt`, and `manifest_report.json`.
  - `preview`:     Render a self-contained interactive 3D HTML5 Canvas viewer
                   for visual verification against source photos or wrist frames.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import pathlib
import re
import shutil
import sys
from typing import Any, Mapping, Sequence
from xml.etree import ElementTree as ET

Mat3x3 = list[list[float]]
Vec3 = tuple[float, float, float]
QuatXYZW = tuple[float, float, float, float]

VALID_MODALITIES: dict[str, float] = {
    "wrist_rgbd": 0.005,   # +5 mm default obstacle collision padding
    "wrist_rgb": 0.010,    # +10 mm default obstacle collision padding
    "user_photos": 0.025,  # +25 mm default obstacle collision padding
}
VALID_CATEGORIES = frozenset({"static_environment", "fixture", "workpiece"})
VALID_SHAPES = frozenset({"box", "cylinder", "mesh"})
IDENTIFIER_RE = re.compile(r"^[a-zA-Z_][a-zA-Z0-9_]*$")

MIN_DIM_M = 0.005
MAX_DIM_M = 10.0


# ---------------------------------------------------------------------------
# Pure-Python 3D Spatial Math Utilities
# ---------------------------------------------------------------------------

def _dot3(a: Sequence[float], b: Sequence[float]) -> float:
  return float(a[0]) * float(b[0]) + float(a[1]) * float(b[1]) + float(a[2]) * float(b[2])


def _cross3(a: Sequence[float], b: Sequence[float]) -> Vec3:
  ax, ay, az = float(a[0]), float(a[1]), float(a[2])
  bx, by, bz = float(b[0]), float(b[1]), float(b[2])
  return (ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx)


def _norm3(v: Sequence[float]) -> float:
  return math.sqrt(_dot3(v, v))


def _normalize3(v: Sequence[float]) -> Vec3:
  n = _norm3(v)
  if n < 1e-12:
    raise ValueError(f"Cannot normalize zero-length vector: {v}")
  return (float(v[0]) / n, float(v[1]) / n, float(v[2]) / n)


def _matmul3(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> Mat3x3:
  return [
      [sum(float(a[i][k]) * float(b[k][j]) for k in range(3)) for j in range(3)]
      for i in range(3)
  ]


def _matvec3(a: Sequence[Sequence[float]], v: Sequence[float]) -> Vec3:
  return (
      sum(float(a[0][k]) * float(v[k]) for k in range(3)),
      sum(float(a[1][k]) * float(v[k]) for k in range(3)),
      sum(float(a[2][k]) * float(v[k]) for k in range(3)),
  )


def _transpose3(a: Sequence[Sequence[float]]) -> Mat3x3:
  return [[float(a[j][i]) for j in range(3)] for i in range(3)]


def normalize_quat_xyzw(q: Sequence[float]) -> QuatXYZW:
  """Normalizes `[qx, qy, qz, qw]` to unit norm (`< 1e-12` for `icon.Transform`)."""
  vals = [float(x) for x in q]
  if len(vals) != 4:
    raise ValueError(f"Quaternion must have 4 elements [qx, qy, qz, qw], got {len(vals)}.")
  n = math.sqrt(sum(c * c for c in vals))
  if math.isclose(n, 0.0, abs_tol=1e-12):
    raise ValueError("Cannot normalize zero-norm quaternion.")
  return (vals[0] / n, vals[1] / n, vals[2] / n, vals[3] / n)


def quat_to_rotmat_xyzw(q: Sequence[float]) -> Mat3x3:
  """Converts unit `[qx, qy, qz, qw]` to a 3x3 rotation matrix."""
  x, y, z, w = normalize_quat_xyzw(q)
  xx, yy, zz = x * x, y * y, z * z
  xy, xz, yz = x * y, x * z, y * z
  wx, wy, wz = w * x, w * y, w * z
  return [
      [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
      [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
      [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
  ]


def rotmat_to_quat_xyzw(r: Sequence[Sequence[float]]) -> QuatXYZW:
  """Converts a proper 3x3 rotation matrix to unit `[qx, qy, qz, qw]`."""
  m00, m01, m02 = float(r[0][0]), float(r[0][1]), float(r[0][2])
  m10, m11, m12 = float(r[1][0]), float(r[1][1]), float(r[1][2])
  m20, m21, m22 = float(r[2][0]), float(r[2][1]), float(r[2][2])
  trace = m00 + m11 + m22
  if trace > 0.0:
    s = 0.5 / math.sqrt(trace + 1.0)
    w = 0.25 / s
    x = (m21 - m12) * s
    y = (m02 - m20) * s
    z = (m10 - m01) * s
  elif m00 > m11 and m00 > m22:
    s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
    w = (m21 - m12) / s
    x = 0.25 * s
    y = (m01 + m10) / s
    z = (m02 + m20) / s
  elif m11 > m22:
    s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
    w = (m02 - m20) / s
    x = (m01 + m10) / s
    y = 0.25 * s
    z = (m12 + m21) / s
  else:
    s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
    w = (m10 - m01) / s
    x = (m02 + m20) / s
    y = (m12 + m21) / s
    z = 0.25 * s
  return normalize_quat_xyzw((x, y, z, w))


def multiply_poses(
    pos_a: Sequence[float],
    quat_a_xyzw: Sequence[float],
    pos_b: Sequence[float],
    quat_b_xyzw: Sequence[float],
) -> tuple[Vec3, QuatXYZW]:
  """Computes `T_ac = T_ab * T_bc`."""
  r_a = quat_to_rotmat_xyzw(quat_a_xyzw)
  r_b = quat_to_rotmat_xyzw(quat_b_xyzw)
  rot_tb = _matvec3(r_a, pos_b)
  t_c = (
      float(pos_a[0]) + rot_tb[0],
      float(pos_a[1]) + rot_tb[1],
      float(pos_a[2]) + rot_tb[2],
  )
  q_c = rotmat_to_quat_xyzw(_matmul3(r_a, r_b))
  return (t_c, q_c)


def invert_pose(pos: Sequence[float], quat_xyzw: Sequence[float]) -> tuple[Vec3, QuatXYZW]:
  """Computes `T_ba = inv(T_ab)`."""
  r_inv = _transpose3(quat_to_rotmat_xyzw(quat_xyzw))
  t_rot = _matvec3(r_inv, pos)
  return ((-t_rot[0], -t_rot[1], -t_rot[2]), rotmat_to_quat_xyzw(r_inv))


def transform_point(pos: Sequence[float], quat_xyzw: Sequence[float], pt: Sequence[float]) -> Vec3:
  """Transforms 3D point `pt` by rigid pose `(pos, quat_xyzw)`."""
  r = quat_to_rotmat_xyzw(quat_xyzw)
  rp = _matvec3(r, pt)
  return (float(pos[0]) + rp[0], float(pos[1]) + rp[1], float(pos[2]) + rp[2])


def solve_linear_3x3(a: Sequence[Sequence[float]], b: Sequence[float]) -> Vec3:
  """Solves 3x3 linear system `A x = b` via Gaussian elimination with partial pivoting."""
  m = [
      [float(a[0][0]), float(a[0][1]), float(a[0][2]), float(b[0])],
      [float(a[1][0]), float(a[1][1]), float(a[1][2]), float(b[1])],
      [float(a[2][0]), float(a[2][1]), float(a[2][2]), float(b[2])],
  ]
  for col in range(3):
    pivot_row = max(range(col, 3), key=lambda r: abs(m[r][col]))
    if abs(m[pivot_row][col]) < 1e-10:
      raise ValueError("Singular or near-parallel 3x3 system (insufficient baseline).")
    if pivot_row != col:
      m[col], m[pivot_row] = m[pivot_row], m[col]
    pivot = m[col][col]
    for r in range(col + 1, 3):
      factor = m[r][col] / pivot
      for k in range(col, 4):
        m[r][k] -= factor * m[col][k]
  x = [0.0, 0.0, 0.0]
  for r in range(2, -1, -1):
    rhs = m[r][3] - sum(m[r][k] * x[k] for k in range(r + 1, 3))
    x[r] = rhs / m[r][r]
  return (x[0], x[1], x[2])


def look_at_optical_frame(
    camera_pos: Sequence[float],
    target_pos: Sequence[float],
    world_up: Sequence[float] = (0.0, 0.0, 1.0),
) -> QuatXYZW:
  """Builds OpenCV optical frame (`+Z` look-at, `+X` right, `+Y` down) quaternion."""
  z_axis = _normalize3((
      float(target_pos[0]) - float(camera_pos[0]),
      float(target_pos[1]) - float(camera_pos[1]),
      float(target_pos[2]) - float(camera_pos[2]),
  ))
  up = _normalize3(world_up)
  if abs(_dot3(z_axis, up)) > 0.995:
    up = (0.0, 1.0, 0.0)
  x_axis = _normalize3(_cross3(z_axis, up))
  y_axis = _normalize3(_cross3(z_axis, x_axis))
  # Rotation matrix columns are [x_axis, y_axis, z_axis]
  rot: Mat3x3 = [
      [x_axis[0], y_axis[0], z_axis[0]],
      [x_axis[1], y_axis[1], z_axis[1]],
      [x_axis[2], y_axis[2], z_axis[2]],
  ]
  return rotmat_to_quat_xyzw(rot)


# ---------------------------------------------------------------------------
# Step 1: Wrist-Mounted Active Scan Viewpoint Planner
# ---------------------------------------------------------------------------

def plan_wrist_scan_poses(
    roi_bounds: Sequence[float],
    *,
    radius_m: float = 0.55,
    elevations_deg: Sequence[float] = (35.0, 65.0),
    azimuths: int = 4,
    azimuth_start_deg: float = 0.0,
    azimuth_span_deg: float = 360.0,
    min_safe_z_m: float = 0.15,
    min_reach_m: float = 0.15,
    max_reach_m: float = 0.90,
    flange_t_camera: tuple[Sequence[float], Sequence[float]] | None = None,
) -> dict[str, Any]:
  """Plans reach-filtered dome/arc camera optical poses looking at ROI center."""
  if len(roi_bounds) != 6:
    raise ValueError("roi_bounds must have 6 floats: [xmin, xmax, ymin, ymax, zmin, zmax].")
  xmin, xmax, ymin, ymax, zmin, zmax = [float(v) for v in roi_bounds]
  if xmin >= xmax or ymin >= ymax or zmin > zmax:
    raise ValueError(f"Invalid ROI bounds: {roi_bounds}")
  if radius_m <= 0.05:
    raise ValueError(f"radius_m must be > 0.05 m, got {radius_m}")
  if azimuths < 1:
    raise ValueError(f"azimuths must be >= 1, got {azimuths}")

  center: Vec3 = (0.5 * (xmin + xmax), 0.5 * (ymin + ymax), 0.5 * (zmin + zmax))
  cam_t_flange = invert_pose(*flange_t_camera) if flange_t_camera is not None else None

  viewpoints: list[dict[str, Any]] = []
  skipped = 0
  idx = 0

  for elev_deg in elevations_deg:
    el = math.radians(float(elev_deg))
    if not (0.0 < float(elev_deg) <= 90.0):
      raise ValueError(f"Elevation must be in (0, 90] deg, got {elev_deg}")
    horiz_r = radius_m * math.cos(el)
    dz = radius_m * math.sin(el)

    az_count = 1 if abs(float(elev_deg) - 90.0) < 1e-3 else azimuths
    for k in range(az_count):
      if az_count == 1:
        az_deg = float(azimuth_start_deg)
      elif abs(azimuth_span_deg - 360.0) < 1e-6:
        az_deg = float(azimuth_start_deg) + (360.0 * k) / az_count
      else:
        az_deg = float(azimuth_start_deg) + (float(azimuth_span_deg) * k) / (az_count - 1)
      az = math.radians(az_deg)

      cam_pos: Vec3 = (
          center[0] + horiz_r * math.cos(az),
          center[1] + horiz_r * math.sin(az),
          center[2] + dz,
      )
      radial_dist = _norm3(cam_pos)
      if cam_pos[2] < min_safe_z_m or radial_dist < min_reach_m or radial_dist > max_reach_m:
        skipped += 1
        continue

      cam_quat = look_at_optical_frame(cam_pos, center)
      entry: dict[str, Any] = {
          "view_id": f"view_{idx:02d}",
          "elevation_deg": round(float(elev_deg), 3),
          "azimuth_deg": round(az_deg % 360.0, 3),
          "camera_pose_in_root": {
              "position": [round(c, 6) for c in cam_pos],
              "quaternion_xyzw": [round(c, 8) for c in cam_quat],
          },
      }
      if cam_t_flange is not None:
        fl_pos, fl_quat = multiply_poses(cam_pos, cam_quat, cam_t_flange[0], cam_t_flange[1])
        entry["flange_pose_in_root"] = {
            "position": [round(c, 6) for c in fl_pos],
            "quaternion_xyzw": [round(c, 8) for c in fl_quat],
        }
      viewpoints.append(entry)
      idx += 1

  return {
      "roi_center_xyz": [round(c, 6) for c in center],
      "radius_m": float(radius_m),
      "reachable_count": len(viewpoints),
      "skipped_count": skipped,
      "viewpoints": viewpoints,
  }


# ---------------------------------------------------------------------------
# Step 2A: Calibrated RGB-D Pixel / SAM 3 Mask Back-Projection
# ---------------------------------------------------------------------------

def backproject_rgbd_samples(
    intrinsics: Mapping[str, float],
    root_t_camera_pos: Sequence[float],
    root_t_camera_quat_xyzw: Sequence[float],
    samples: Sequence[Mapping[str, float]],
    *,
    min_depth_m: float = 0.05,
    max_depth_m: float = 3.0,
    outlier_trim_fraction: float = 0.05,
) -> dict[str, Any]:
  """Back-projects RGB-D `(u, v, depth_m)` samples into `root` and fits box bounds."""
  fx = float(intrinsics["fx"])
  fy = float(intrinsics["fy"])
  cx = float(intrinsics["cx"])
  cy = float(intrinsics["cy"])
  if fx <= 0.0 or fy <= 0.0:
    raise ValueError(f"Camera focal lengths must be > 0, got fx={fx}, fy={fy}.")
  if not (0.0 <= outlier_trim_fraction < 0.45):
    raise ValueError(f"outlier_trim_fraction must be in [0.0, 0.45), got {outlier_trim_fraction}.")

  points_root: list[Vec3] = []
  rejected = 0
  for s in samples:
    d = float(s["depth_m"])
    if not math.isfinite(d) or d < min_depth_m or d > max_depth_m:
      rejected += 1
      continue
    u = float(s["u"])
    v = float(s["v"])
    p_cam = ((u - cx) * d / fx, (v - cy) * d / fy, d)
    points_root.append(transform_point(root_t_camera_pos, root_t_camera_quat_xyzw, p_cam))

  if not points_root:
    raise ValueError("No valid depth samples remained after range filtering.")

  def _trimmed_bounds(axis_idx: int) -> tuple[float, float]:
    vals = sorted(p[axis_idx] for p in points_root)
    n = len(vals)
    trim = int(math.floor(n * outlier_trim_fraction)) if n >= 10 else 0
    lo_idx = min(trim, n - 1)
    hi_idx = max(lo_idx, n - 1 - trim)
    return (vals[lo_idx], vals[hi_idx])

  xmin, xmax = _trimmed_bounds(0)
  ymin, ymax = _trimmed_bounds(1)
  zmin, zmax = _trimmed_bounds(2)

  center = (0.5 * (xmin + xmax), 0.5 * (ymin + ymax), 0.5 * (zmin + zmax))
  size = (xmax - xmin, ymax - ymin, zmax - zmin)

  return {
      "valid_sample_count": len(points_root),
      "rejected_sample_count": rejected,
      "min_xyz": [round(xmin, 6), round(ymin, 6), round(zmin, 6)],
      "max_xyz": [round(xmax, 6), round(ymax, 6), round(zmax, 6)],
      "center_xyz": [round(c, 6) for c in center],
      "size_xyz": [round(s, 6) for s in size],
      "points_in_root": [[round(c, 6) for c in p] for p in points_root],
  }


# ---------------------------------------------------------------------------
# Step 2B: Calibrated Multi-View RGB Ray Triangulation
# ---------------------------------------------------------------------------

def triangulate_multi_view_point(observations: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
  """Triangulates a 3D `root` point from `>= 2` calibrated camera ray observations."""
  if len(observations) < 2:
    raise ValueError(f"At least 2 calibrated observations are required, got {len(observations)}.")

  a_mat: Mat3x3 = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
  b_vec = [0.0, 0.0, 0.0]
  rays: list[tuple[Vec3, Vec3, Mapping[str, Any]]] = []

  for obs in observations:
    intr = obs["intrinsics"]
    fx, fy = float(intr["fx"]), float(intr["fy"])
    cx, cy = float(intr["cx"]), float(intr["cy"])
    if fx <= 0.0 or fy <= 0.0:
      raise ValueError("Camera focal lengths fx, fy must be > 0.")

    pose = obs["root_t_camera"]
    o_i: Vec3 = (
        float(pose["position"][0]),
        float(pose["position"][1]),
        float(pose["position"][2]),
    )
    r_rc = quat_to_rotmat_xyzw(pose["quaternion_xyzw"])
    u, v = float(obs["pixel_uv"][0]), float(obs["pixel_uv"][1])
    d_cam = _normalize3(((u - cx) / fx, (v - cy) / fy, 1.0))
    d_i = _normalize3(_matvec3(r_rc, d_cam))

    # P_i = I - d_i d_i^T
    for r in range(3):
      for c in range(3):
        p_rc = (1.0 if r == c else 0.0) - d_i[r] * d_i[c]
        a_mat[r][c] += p_rc
        b_vec[r] += p_rc * o_i[c]

    rays.append((o_i, d_i, obs))

  pt = solve_linear_3x3(a_mat, b_vec)

  ray_dists: list[float] = []
  reproj_sq_errors: list[float] = []
  per_view: list[dict[str, Any]] = []

  for idx, (o_i, d_i, obs) in enumerate(rays):
    diff = (pt[0] - o_i[0], pt[1] - o_i[1], pt[2] - o_i[2])
    proj_len = _dot3(diff, d_i)
    closest = (o_i[0] + proj_len * d_i[0], o_i[1] + proj_len * d_i[1], o_i[2] + proj_len * d_i[2])
    dist_m = _norm3((pt[0] - closest[0], pt[1] - closest[1], pt[2] - closest[2]))
    ray_dists.append(dist_m)

    # Reproject pt back into camera optical frame
    pose = obs["root_t_camera"]
    cam_t_root_pos, cam_t_root_quat = invert_pose(pose["position"], pose["quaternion_xyzw"])
    p_cam = transform_point(cam_t_root_pos, cam_t_root_quat, pt)
    if p_cam[2] <= 1e-6:
      raise ValueError(
          f"Triangulated point lies behind camera in view '{obs.get('view_id', idx)}' (z_cam={p_cam[2]:.4f})."
      )
    intr = obs["intrinsics"]
    u_hat = float(intr["fx"]) * (p_cam[0] / p_cam[2]) + float(intr["cx"])
    v_hat = float(intr["fy"]) * (p_cam[1] / p_cam[2]) + float(intr["cy"])
    u_obs, v_obs = float(obs["pixel_uv"][0]), float(obs["pixel_uv"][1])
    px_err = math.hypot(u_hat - u_obs, v_hat - v_obs)
    reproj_sq_errors.append(px_err * px_err)
    per_view.append({
        "view_id": obs.get("view_id", f"view_{idx:02d}"),
        "ray_distance_m": round(dist_m, 6),
        "reprojection_error_px": round(px_err, 4),
    })

  rms_px = math.sqrt(sum(reproj_sq_errors) / len(reproj_sq_errors))
  return {
      "point_in_root": [round(c, 6) for c in pt],
      "mean_ray_distance_m": round(sum(ray_dists) / len(ray_dists), 6),
      "max_ray_distance_m": round(max(ray_dists), 6),
      "rms_reprojection_error_px": round(rms_px, 4),
      "per_view": per_view,
  }


# ---------------------------------------------------------------------------
# Step 3A: Strict Intrinsic Core Manifest Auditor
# ---------------------------------------------------------------------------

@dataclasses.dataclass(frozen=True)
class AuditReport:
  ok: bool
  errors: list[str]
  warnings: list[str]


def _resolve_padding_m(obj: Mapping[str, Any], modality: str) -> float:
  if "padding_m" in obj and obj["padding_m"] is not None:
    return float(obj["padding_m"])
  category = str(obj.get("category", ""))
  if category == "workpiece":
    return 0.0
  return VALID_MODALITIES.get(modality, 0.010)


def _object_padded_aabb(obj: Mapping[str, Any], padding_m: float) -> tuple[Vec3, Vec3]:
  """Computes conservative world AABB `(min_xyz, max_xyz)` of a padded object."""
  pose = obj["pose_in_root"]
  pos = [float(v) for v in pose["position"]]
  rot = quat_to_rotmat_xyzw(pose["quaternion_xyzw"])
  shape = str(obj["shape"])
  if shape in ("box", "mesh"):
    sx, sy, sz = [float(v) for v in obj["size_xyz"]]
    hx = 0.5 * sx + padding_m
    hy = 0.5 * sy + padding_m
    hz = 0.5 * sz + padding_m
  elif shape == "cylinder":
    r = float(obj["radius_m"]) + padding_m
    hz = 0.5 * float(obj["length_m"]) + padding_m
    hx, hy = r, r
  else:
    raise ValueError(f"Unsupported shape: {shape}")

  # Exact rotated half-extents of the local bounding box
  ex = abs(rot[0][0]) * hx + abs(rot[0][1]) * hy + abs(rot[0][2]) * hz
  ey = abs(rot[1][0]) * hx + abs(rot[1][1]) * hy + abs(rot[1][2]) * hz
  ez = abs(rot[2][0]) * hx + abs(rot[2][1]) * hy + abs(rot[2][2]) * hz
  return (
      (pos[0] - ex, pos[1] - ey, pos[2] - ez),
      (pos[0] + ex, pos[1] + ey, pos[2] + ez),
  )


def _aabb_intersects_vertical_cylinder(
    aabb_min: Vec3,
    aabb_max: Vec3,
    cyl_xy: Sequence[float],
    cyl_r: float,
    cyl_zmin: float,
    cyl_zmax: float,
) -> bool:
  if aabb_max[2] <= cyl_zmin or aabb_min[2] >= cyl_zmax:
    return False
  cx, cy = float(cyl_xy[0]), float(cyl_xy[1])
  nearest_x = max(aabb_min[0], min(cx, aabb_max[0]))
  nearest_y = max(aabb_min[1], min(cy, aabb_max[1]))
  dist_sq = (nearest_x - cx) ** 2 + (nearest_y - cy) ** 2
  return dist_sq < (cyl_r * cyl_r)


def _check_unit_quaternion(q: Any, label: str, errors: list[str]) -> bool:
  if not isinstance(q, (list, tuple)) or len(q) != 4:
    errors.append(f"{label}: quaternion_xyzw must be a 4-element list [qx, qy, qz, qw].")
    return False
  try:
    vals = [float(v) for v in q]
  except (TypeError, ValueError):
    errors.append(f"{label}: quaternion_xyzw contains non-numeric values.")
    return False
  norm = math.sqrt(sum(c * c for c in vals))
  if abs(norm - 1.0) > 1e-4:
    errors.append(
        f"{label}: quaternion_xyzw is not unit-normalized (||q|| = {norm:.6f}; Intrinsic Core requires unit quaternions)."
    )
    return False
  return True


def audit_scene_manifest(manifest: Mapping[str, Any]) -> AuditReport:
  """Audits `scene_manifest.json` against Intrinsic Core SI, geometry & safety rules."""
  errors: list[str] = []
  warnings: list[str] = []

  modality = str(manifest.get("modality", ""))
  if modality not in VALID_MODALITIES:
    errors.append(
        f"Invalid modality '{modality}'. Must be one of: {sorted(VALID_MODALITIES.keys())}."
    )

  if modality == "user_photos":
    anchor = str(manifest.get("scale_anchor", "")).strip()
    if not anchor:
      errors.append(
          "modality='user_photos' requires a non-empty 'scale_anchor' documenting the physical meter reference."
      )

  keepout = manifest.get("robot_base_keepout") or {
      "center_xy": [0.0, 0.0],
      "radius_m": 0.09,
      "z_min_m": 0.005,
      "z_max_m": 0.35,
  }
  k_xy = keepout.get("center_xy", [0.0, 0.0])
  k_r = float(keepout.get("radius_m", 0.09))
  k_zmin = float(keepout.get("z_min_m", 0.005))
  k_zmax = float(keepout.get("z_max_m", 0.35))

  objects = manifest.get("objects")
  if not isinstance(objects, list) or not objects:
    errors.append("'objects' must be a non-empty list of SceneObject definitions.")
    return AuditReport(ok=False, errors=errors, warnings=warnings)

  seen_names: set[str] = set()
  for idx, obj in enumerate(objects):
    label = f"objects[{idx}]"
    if not isinstance(obj, Mapping):
      errors.append(f"{label}: must be a JSON object.")
      continue
    name = str(obj.get("name", ""))
    if not IDENTIFIER_RE.match(name):
      errors.append(f"{label}: invalid object name '{name}' (must match ^[a-zA-Z_][a-zA-Z0-9_]*$).")
    elif name in seen_names:
      errors.append(f"{label}: duplicate object name '{name}'.")
    else:
      seen_names.add(name)
    label = f"object '{name or idx}'"

    category = str(obj.get("category", ""))
    if category not in VALID_CATEGORIES:
      errors.append(f"{label}: invalid category '{category}' (expected {sorted(VALID_CATEGORIES)}).")

    shape = str(obj.get("shape", ""))
    if shape not in VALID_SHAPES:
      errors.append(f"{label}: invalid shape '{shape}' (expected {sorted(VALID_SHAPES)}).")

    dims_ok = True
    if shape in ("box", "mesh"):
      size = obj.get("size_xyz")
      if not isinstance(size, (list, tuple)) or len(size) != 3:
        errors.append(f"{label}: shape '{shape}' requires 3-element 'size_xyz' in meters.")
        dims_ok = False
      else:
        for axis, val in zip(("X", "Y", "Z"), size):
          d = float(val)
          if d > MAX_DIM_M:
            errors.append(
                f"{label}: size_{axis}={d} m exceeds {MAX_DIM_M} m (likely millimeters instead of SI meters -> causes 'Large volume mesh detected')."
            )
            dims_ok = False
          elif d < MIN_DIM_M:
            errors.append(f"{label}: size_{axis}={d} m is below minimum {MIN_DIM_M} m.")
            dims_ok = False
      if shape == "mesh" and not str(obj.get("mesh_path", "")).strip():
        errors.append(f"{label}: shape 'mesh' requires a non-empty 'mesh_path'.")
    elif shape == "cylinder":
      r_val = float(obj.get("radius_m", -1.0))
      l_val = float(obj.get("length_m", -1.0))
      for dim_name, d in (("diameter", 2.0 * r_val), ("length_m", l_val)):
        if d > MAX_DIM_M:
          errors.append(
              f"{label}: {dim_name}={d} m exceeds {MAX_DIM_M} m (likely millimeter units instead of SI meters)."
          )
          dims_ok = False
        elif d < MIN_DIM_M:
          errors.append(f"{label}: {dim_name}={d} m is below minimum {MIN_DIM_M} m.")
          dims_ok = False

    is_static = bool(obj.get("static", category != "workpiece"))
    if "mass_kg" in obj and obj["mass_kg"] is not None:
      if float(obj["mass_kg"]) <= 0.0:
        errors.append(f"{label}: mass_kg must be strictly > 0.0, got {obj['mass_kg']}.")
    elif not is_static:
      warnings.append(f"{label}: dynamic object omits 'mass_kg'; defaulting to 0.5 kg.")

    padding_m = _resolve_padding_m(obj, modality)
    if padding_m < 0.0:
      errors.append(f"{label}: padding_m must be >= 0.0, got {padding_m}.")
    elif modality == "user_photos" and category == "fixture" and padding_m == 0.0:
      warnings.append(
          f"{label}: 'user_photos' fixture has padding_m=0.0; consider >= 0.015 m until verified on hardware."
      )

    pose = obj.get("pose_in_root")
    pose_ok = False
    if not isinstance(pose, Mapping):
      errors.append(f"{label}: missing 'pose_in_root'.")
    else:
      pos = pose.get("position")
      if not isinstance(pos, (list, tuple)) or len(pos) != 3:
        errors.append(f"{label}: pose_in_root.position must be [x, y, z] in meters.")
      else:
        pose_ok = _check_unit_quaternion(pose.get("quaternion_xyzw"), label, errors)

    if dims_ok and pose_ok and padding_m >= 0.0 and category in ("static_environment", "fixture"):
      aabb_min, aabb_max = _object_padded_aabb(obj, padding_m)
      if _aabb_intersects_vertical_cylinder(aabb_min, aabb_max, k_xy, k_r, k_zmin, k_zmax):
        errors.append(
            f"{label}: padded obstacle AABB {tuple(round(v, 4) for v in aabb_min)}..{tuple(round(v, 4) for v in aabb_max)} "
            f"intersects robot_base_keepout cylinder (center={k_xy}, r={k_r} m, z=[{k_zmin}, {k_zmax}] m)."
        )

  frames = manifest.get("frames", [])
  if not isinstance(frames, list):
    errors.append("'frames' must be a list when provided.")
  else:
    seen_frames: set[str] = set()
    for fidx, fr in enumerate(frames):
      flabel = f"frames[{fidx}]"
      if not isinstance(fr, Mapping):
        errors.append(f"{flabel}: must be a JSON object.")
        continue
      fname = str(fr.get("name", ""))
      if not IDENTIFIER_RE.match(fname):
        errors.append(f"{flabel}: invalid frame name '{fname}'.")
      elif fname in seen_frames:
        errors.append(f"{flabel}: duplicate frame name '{fname}'.")
      else:
        seen_frames.add(fname)
      parent = str(fr.get("parent", "root"))
      if parent != "root" and parent not in seen_names:
        errors.append(f"frame '{fname}': unknown parent '{parent}' (must be 'root' or a declared object).")
      fpose = fr.get("pose_in_parent")
      if not isinstance(fpose, Mapping):
        errors.append(f"frame '{fname}': missing 'pose_in_parent'.")
      else:
        fpos = fpose.get("position")
        if not isinstance(fpos, (list, tuple)) or len(fpos) != 3:
          errors.append(f"frame '{fname}': pose_in_parent.position must be [x, y, z].")
        _check_unit_quaternion(fpose.get("quaternion_xyzw"), f"frame '{fname}'", errors)

  return AuditReport(ok=(len(errors) == 0), errors=errors, warnings=warnings)


# ---------------------------------------------------------------------------
# Step 3B: Parametric STL, SDF & ObjectWorldUpdates (.updates.pbtxt) Exporters
# ---------------------------------------------------------------------------

def _write_ascii_stl(path: pathlib.Path, solid_name: str, triangles: Sequence[tuple[Vec3, Vec3, Vec3]]) -> None:
  lines = [f"solid {solid_name}"]
  for v0, v1, v2 in triangles:
    e1 = (v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2])
    e2 = (v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2])
    try:
      n = _normalize3(_cross3(e1, e2))
    except ValueError:
      continue
    lines.append(f"  facet normal {n[0]:.6e} {n[1]:.6e} {n[2]:.6e}")
    lines.append("    outer loop")
    lines.append(f"      vertex {v0[0]:.6e} {v0[1]:.6e} {v0[2]:.6e}")
    lines.append(f"      vertex {v1[0]:.6e} {v1[1]:.6e} {v1[2]:.6e}")
    lines.append(f"      vertex {v2[0]:.6e} {v2[1]:.6e} {v2[2]:.6e}")
    lines.append("    endloop")
    lines.append("  endfacet")
  lines.append(f"endsolid {solid_name}")
  path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _box_triangles(sx: float, sy: float, sz: float) -> list[tuple[Vec3, Vec3, Vec3]]:
  hx, hy, hz = 0.5 * sx, 0.5 * sy, 0.5 * sz
  v = [
      (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
      (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
  ]
  faces = [
      (0, 2, 1), (0, 3, 2),  # -Z
      (4, 5, 6), (4, 6, 7),  # +Z
      (0, 1, 5), (0, 5, 4),  # -Y
      (3, 7, 6), (3, 6, 2),  # +Y
      (0, 4, 7), (0, 7, 3),  # -X
      (1, 2, 6), (1, 6, 5),  # +X
  ]
  return [(v[a], v[b], v[c]) for a, b, c in faces]


def _cylinder_triangles(radius: float, length: float, segments: int = 24) -> list[tuple[Vec3, Vec3, Vec3]]:
  hz = 0.5 * length
  top_c: Vec3 = (0.0, 0.0, hz)
  bot_c: Vec3 = (0.0, 0.0, -hz)
  top_ring: list[Vec3] = []
  bot_ring: list[Vec3] = []
  for i in range(segments):
    ang = (2.0 * math.pi * i) / segments
    x, y = radius * math.cos(ang), radius * math.sin(ang)
    top_ring.append((x, y, hz))
    bot_ring.append((x, y, -hz))

  tris: list[tuple[Vec3, Vec3, Vec3]] = []
  for i in range(segments):
    j = (i + 1) % segments
    # Top cap (+Z), bottom cap (-Z), side quad
    tris.append((top_c, top_ring[i], top_ring[j]))
    tris.append((bot_c, bot_ring[j], bot_ring[i]))
    tris.append((bot_ring[i], bot_ring[j], top_ring[j]))
    tris.append((bot_ring[i], top_ring[j], top_ring[i]))
  return tris


def _compute_inertia(obj: Mapping[str, Any], mass_kg: float) -> tuple[float, float, float]:
  shape = str(obj["shape"])
  if shape in ("box", "mesh"):
    sx, sy, sz = [float(v) for v in obj["size_xyz"]]
    ixx = (mass_kg / 12.0) * (sy * sy + sz * sz)
    iyy = (mass_kg / 12.0) * (sx * sx + sz * sz)
    izz = (mass_kg / 12.0) * (sx * sx + sy * sy)
  else:
    r = float(obj["radius_m"])
    length = float(obj["length_m"])
    ixx = (mass_kg / 12.0) * (3.0 * r * r + length * length)
    iyy = ixx
    izz = 0.5 * mass_kg * r * r
  floor = 1e-6
  return (max(ixx, floor), max(iyy, floor), max(izz, floor))


def _render_sdf(
    obj: Mapping[str, Any],
    *,
    visual_mesh_filename: str,
    padding_m: float,
) -> str:
  """Generates a compliant SDF 1.7 XML string with root link at identity pose."""
  name = str(obj["name"])
  category = str(obj["category"])
  shape = str(obj["shape"])
  is_static = bool(obj.get("static", category != "workpiece"))
  mass_kg = float(obj.get("mass_kg", 1.0 if is_static else 0.5))
  ixx, iyy, izz = _compute_inertia(obj, mass_kg)
  rgba = obj.get("rgba", [0.65, 0.68, 0.72, 1.0])
  rgba_str = " ".join(f"{float(c):.4f}" for c in rgba)

  sdf = ET.Element("sdf", version="1.7")
  model = ET.SubElement(sdf, "model", name=name)
  ET.SubElement(model, "static").text = "true" if is_static else "false"
  # Root link MUST stay at identity pose (0 0 0 0 0 0); world pose lives in ObjectWorldUpdates.
  link = ET.SubElement(model, "link", name=f"{name}_link")
  ET.SubElement(link, "pose").text = "0 0 0 0 0 0"

  inertial = ET.SubElement(link, "inertial")
  ET.SubElement(inertial, "mass").text = f"{mass_kg:.6f}"
  inertia = ET.SubElement(inertial, "inertia")
  ET.SubElement(inertia, "ixx").text = f"{ixx:.6e}"
  ET.SubElement(inertia, "ixy").text = "0"
  ET.SubElement(inertia, "ixz").text = "0"
  ET.SubElement(inertia, "iyy").text = f"{iyy:.6e}"
  ET.SubElement(inertia, "iyz").text = "0"
  ET.SubElement(inertia, "izz").text = f"{izz:.6e}"

  visual = ET.SubElement(link, "visual", name="visual")
  vis_geom = ET.SubElement(visual, "geometry")
  vis_mesh = ET.SubElement(vis_geom, "mesh")
  ET.SubElement(vis_mesh, "uri").text = f"model://{visual_mesh_filename}"
  material = ET.SubElement(visual, "material")
  ET.SubElement(material, "ambient").text = rgba_str
  ET.SubElement(material, "diffuse").text = rgba_str

  collision = ET.SubElement(link, "collision", name="collision")
  col_geom = ET.SubElement(collision, "geometry")
  if shape in ("box", "mesh"):
    sx, sy, sz = [float(v) + 2.0 * padding_m for v in obj["size_xyz"]]
    col_box = ET.SubElement(col_geom, "box")
    ET.SubElement(col_box, "size").text = f"{sx:.6f} {sy:.6f} {sz:.6f}"
  else:
    r = float(obj["radius_m"]) + padding_m
    length = float(obj["length_m"]) + 2.0 * padding_m
    col_cyl = ET.SubElement(col_geom, "cylinder")
    ET.SubElement(col_cyl, "radius").text = f"{r:.6f}"
    ET.SubElement(col_cyl, "length").text = f"{length:.6f}"

  ET.indent(sdf, space="  ")
  return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(sdf, encoding="unicode") + "\n"


def _format_pose_pbtxt(pos: Sequence[float], quat_xyzw: Sequence[float], indent: str) -> str:
  q = normalize_quat_xyzw(quat_xyzw)
  return (
      f"{indent}position {{\n"
      f"{indent}  x: {float(pos[0]):.8f}\n"
      f"{indent}  y: {float(pos[1]):.8f}\n"
      f"{indent}  z: {float(pos[2]):.8f}\n"
      f"{indent}}}\n"
      f"{indent}orientation {{\n"
      f"{indent}  x: {q[0]:.10f}\n"
      f"{indent}  y: {q[1]:.10f}\n"
      f"{indent}  z: {q[2]:.10f}\n"
      f"{indent}  w: {q[3]:.10f}\n"
      f"{indent}}}\n"
  )


def _render_updates_pbtxt(manifest: Mapping[str, Any]) -> str:
  """Renders `ObjectWorldUpdates` textproto placing every object & frame in `root`."""
  lines = [
      "# Auto-generated by intrinsic-digital-twin/scripts/digital_twin_builder.py",
      f"# Workcell: {manifest.get('workcell_name', 'workcell')} | Modality: {manifest.get('modality', '')}",
      "# Root entity transforms inside each SceneObject remain identity; placement lives here.",
      "",
  ]
  for obj in manifest["objects"]:
    name = str(obj["name"])
    pose = obj["pose_in_root"]
    lines.append("updates {")
    lines.append("  update_transform {")
    lines.append('    node_a { by_name { object_name: "root" } }')
    lines.append(f'    node_b {{ by_name {{ object_name: "{name}" }} }}')
    lines.append("    a_t_b {")
    lines.append(_format_pose_pbtxt(pose["position"], pose["quaternion_xyzw"], "      ").rstrip())
    lines.append("    }")
    lines.append(f'    node_to_update {{ by_name {{ object_name: "{name}" }} }}')
    lines.append("  }")
    lines.append("}")

  for fr in manifest.get("frames", []):
    fname = str(fr["name"])
    parent = str(fr.get("parent", "root"))
    fpose = fr["pose_in_parent"]
    lines.append("updates {")
    lines.append("  create_frame {")
    lines.append(f'    new_frame_name: "{fname}"')
    lines.append(f'    parent_object {{ by_name {{ object_name: "{parent}" }} }}')
    lines.append("    parent_t_new_frame {")
    lines.append(_format_pose_pbtxt(fpose["position"], fpose["quaternion_xyzw"], "      ").rstrip())
    lines.append("    }")
    lines.append("  }")
    lines.append("}")

  return "\n".join(lines) + "\n"


def build_digital_twin_bundle(
    manifest: Mapping[str, Any],
    out_dir: str | pathlib.Path,
) -> dict[str, Any]:
  """Audits `manifest` and emits flat `SceneObject` folders + `.updates.pbtxt`."""
  report = audit_scene_manifest(manifest)
  if not report.ok:
    raise ValueError("Manifest failed audit:\n  - " + "\n  - ".join(report.errors))

  out_path = pathlib.Path(out_dir)
  scene_objects_dir = out_path / "scene_objects"
  scene_objects_dir.mkdir(parents=True, exist_ok=True)

  modality = str(manifest["modality"])
  emitted_objects: list[dict[str, Any]] = []

  for obj in manifest["objects"]:
    name = str(obj["name"])
    shape = str(obj["shape"])
    padding_m = _resolve_padding_m(obj, modality)
    obj_dir = scene_objects_dir / name
    obj_dir.mkdir(parents=True, exist_ok=True)

    mesh_src = str(obj.get("mesh_path", "")).strip()
    if mesh_src and pathlib.Path(mesh_src).is_file():
      ext = pathlib.Path(mesh_src).suffix or ".stl"
      vis_filename = f"{name}_visual{ext}"
      shutil.copy2(mesh_src, obj_dir / vis_filename)
    else:
      vis_filename = f"{name}_visual.stl"
      if shape in ("box", "mesh"):
        sx, sy, sz = [float(v) for v in obj["size_xyz"]]
        tris = _box_triangles(sx, sy, sz)
      else:
        tris = _cylinder_triangles(float(obj["radius_m"]), float(obj["length_m"]))
      _write_ascii_stl(obj_dir / vis_filename, name, tris)

    sdf_path = obj_dir / f"{name}.sdf"
    sdf_path.write_text(
        _render_sdf(obj, visual_mesh_filename=vis_filename, padding_m=padding_m),
        encoding="utf-8",
    )
    emitted_objects.append({
        "name": name,
        "category": obj["category"],
        "shape": shape,
        "effective_padding_m": padding_m,
        "sdf_path": str(sdf_path),
        "visual_mesh_path": str(obj_dir / vis_filename),
    })

  pbtxt_path = out_path / "digital_twin.updates.pbtxt"
  pbtxt_path.write_text(_render_updates_pbtxt(manifest), encoding="utf-8")

  summary = {
      "workcell_name": manifest.get("workcell_name", "workcell"),
      "modality": modality,
      "scale_anchor": manifest.get("scale_anchor", "calibrated_fk"),
      "audit_ok": True,
      "warnings": report.warnings,
      "updates_pbtxt": str(pbtxt_path),
      "objects": emitted_objects,
      "frame_count": len(manifest.get("frames", [])),
  }
  report_path = out_path / "manifest_report.json"
  report_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
  summary["report_path"] = str(report_path)
  return summary


# ---------------------------------------------------------------------------
# Step 4: Self-Contained Interactive 3D HTML5 Preview Generator
# ---------------------------------------------------------------------------

def _resolve_preview_payload(manifest: Mapping[str, Any]) -> dict[str, Any]:
  """Builds normalized 3D scene payload (all poses & frames resolved to `root`)."""
  report = audit_scene_manifest(manifest)
  if not report.ok:
    raise ValueError("Manifest failed audit:\n  - " + "\n  - ".join(report.errors))

  modality = str(manifest["modality"])
  obj_poses: dict[str, tuple[Vec3, QuatXYZW]] = {}
  preview_objects: list[dict[str, Any]] = []

  min_x = min_y = min_z = float("inf")
  max_x = max_y = max_z = float("-inf")

  for obj in manifest["objects"]:
    name = str(obj["name"])
    category = str(obj["category"])
    shape = str(obj["shape"])
    pose = obj["pose_in_root"]
    pos: Vec3 = (float(pose["position"][0]), float(pose["position"][1]), float(pose["position"][2]))
    quat = normalize_quat_xyzw(pose["quaternion_xyzw"])
    rot = quat_to_rotmat_xyzw(quat)
    pad = _resolve_padding_m(obj, modality)
    obj_poses[name] = (pos, quat)

    rgba = obj.get("rgba")
    if not rgba or len(rgba) < 3:
      if category == "workpiece":
        rgb = [76, 148, 220]
      elif category == "fixture":
        rgb = [104, 134, 96]
      else:
        rgb = [214, 216, 220]
    else:
      rgb = [max(0, min(255, int(round(float(c) * 255.0)))) for c in rgba[:3]]

    aabb_min, aabb_max = _object_padded_aabb(obj, pad)
    # Use tabletop/fixtures/workpieces primarily for framing; include static if no others
    if category != "static_environment" or len(manifest["objects"]) == 1 or name == "worktable":
      min_x = min(min_x, aabb_min[0])
      min_y = min(min_y, aabb_min[1])
      min_z = min(min_z, aabb_min[2])
      max_x = max(max_x, aabb_max[0])
      max_y = max(max_y, aabb_max[1])
      max_z = max(max_z, aabb_max[2])

    is_keepout = category == "static_environment" and ("keepout" in name.lower() or "wall" in name.lower() or "fence" in name.lower() or "chair" in name.lower() or "rack" in name.lower())
    entry: dict[str, Any] = {
        "name": name,
        "category": category,
        "is_keepout": is_keepout,
        "shape": shape,
        "pos": [round(c, 6) for c in pos],
        "rot": [[round(v, 7) for v in row] for row in rot],
        "pad": round(pad, 6),
        "rgb": rgb,
    }
    if shape in ("box", "mesh"):
      entry["size"] = [round(float(v), 6) for v in obj["size_xyz"]]
    else:
      entry["radius"] = round(float(obj["radius_m"]), 6)
      entry["length"] = round(float(obj["length_m"]), 6)
    preview_objects.append(entry)

  if not math.isfinite(min_x):
    min_x, max_x, min_y, max_y, min_z, max_z = -0.5, 0.5, -0.5, 0.5, 0.0, 0.5

  # Include robot base origin in camera framing
  min_x, max_x = min(min_x, -0.15), max(max_x, 0.15)
  min_y, max_y = min(min_y, -0.15), max(max_y, 0.15)
  min_z, max_z = min(min_z, 0.0), max(max_z, 0.25)

  resolved_frames: list[dict[str, Any]] = [
      {"name": "root (robot base)", "pos": [0.0, 0.0, 0.0]}
  ]
  for fr in manifest.get("frames", []):
    fname = str(fr["name"])
    parent = str(fr.get("parent", "root"))
    fpos = fr["pose_in_parent"]["position"]
    if parent == "root":
      world_pos: Vec3 = (float(fpos[0]), float(fpos[1]), float(fpos[2]))
    else:
      p_pos, p_quat = obj_poses[parent]
      world_pos = transform_point(p_pos, p_quat, fpos)
    resolved_frames.append({"name": fname, "pos": [round(c, 6) for c in world_pos]})

  keepout = manifest.get("robot_base_keepout") or {
      "center_xy": [0.0, 0.0],
      "radius_m": 0.09,
      "z_min_m": 0.005,
      "z_max_m": 0.25,
  }
  center = [
      round(0.5 * (min_x + max_x), 4),
      round(0.5 * (min_y + max_y), 4),
      round(0.5 * (min_z + max_z), 4),
  ]
  span = max(max_x - min_x, max_y - min_y, max_z - min_z, 0.5)

  return {
      "workcell_name": str(manifest.get("workcell_name", "workcell")),
      "modality": modality,
      "default_padding_mm": int(round(VALID_MODALITIES[modality] * 1000)),
      "objects": preview_objects,
      "frames": resolved_frames,
      "robot_base_keepout": {
          "center_xy": [float(keepout.get("center_xy", [0.0, 0.0])[0]), float(keepout.get("center_xy", [0.0, 0.0])[1])],
          "radius_m": float(keepout.get("radius_m", 0.09)),
          "z_top_m": min(float(keepout.get("z_max_m", 0.25)), 0.25),
      },
      "framing": {
          "target": center,
          "dist": round(span * 1.45, 3),
          "grid_min_x": round(math.floor((min_x - 0.2) * 5.0) / 5.0, 2),
          "grid_max_x": round(math.ceil((max_x + 0.2) * 5.0) / 5.0, 2),
          "grid_min_y": round(math.floor((min_y - 0.2) * 5.0) / 5.0, 2),
          "grid_max_y": round(math.ceil((max_y + 0.2) * 5.0) / 5.0, 2),
      },
  }


def render_preview_html(manifest: Mapping[str, Any]) -> str:
  """Generates a compact, theme-aware 3D HTML5 Canvas digital twin preview."""
  payload = _resolve_preview_payload(manifest)
  safe_json = json.dumps(payload).replace("</", "<\\/")
  pad_mm = payload["default_padding_mm"]
  obj_count = len(payload["objects"])
  frame_count = max(0, len(payload["frames"]) - 1)
  modality = payload["modality"]
  workcell = payload["workcell_name"]

  return f"""<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8" />
  <title>{workcell} — Digital Twin Preview</title>
  <script src="https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js"></script>
</head>
<body class="bg-transparent text-[var(--foreground)] antialiased p-0 m-0 select-none">
  <div class="py-1.5 space-y-2">
    <div class="flex flex-wrap items-center justify-between gap-2 pb-1.5 border-b border-[var(--card-border)] text-xs">
      <div class="flex items-center gap-1">
        <button data-preset="front" class="preset-btn px-2 py-1 rounded border border-[var(--card-border)] bg-[var(--card)] hover:bg-[var(--accent)] transition">Front</button>
        <button data-preset="diag" class="preset-btn px-2 py-1 rounded border border-[var(--card-border)] bg-[var(--card)] hover:bg-[var(--accent)] transition">Diagonal</button>
        <button data-preset="iso" class="preset-btn px-2 py-1 rounded border border-[var(--card-border)] bg-[var(--card)] hover:bg-[var(--accent)] transition">Isometric</button>
        <button data-preset="top" class="preset-btn px-2 py-1 rounded border border-[var(--card-border)] bg-[var(--card)] hover:bg-[var(--accent)] transition">Top-Down</button>
      </div>
      <div class="flex items-center gap-3 text-[var(--muted-foreground)]">
        <label class="flex items-center gap-1 cursor-pointer">
          <input id="chkPad" type="checkbox" checked class="accent-[var(--primary)]" />
          <span>+{pad_mm} mm Padding</span>
        </label>
        <label class="flex items-center gap-1 cursor-pointer">
          <input id="chkFrames" type="checkbox" checked class="accent-[var(--primary)]" />
          <span>Frames</span>
        </label>
        <label class="flex items-center gap-1 cursor-pointer">
          <input id="chkKeepout" type="checkbox" checked class="accent-[var(--primary)]" />
          <span>Keep-outs</span>
        </label>
      </div>
    </div>

    <div class="relative w-full">
      <canvas id="cv" width="760" height="330" class="w-full h-[330px] rounded border border-[var(--card-border)] cursor-grab active:cursor-grabbing block"></canvas>
      <div class="pointer-events-none absolute bottom-2 left-2.5 px-2 py-1 rounded text-xs font-mono bg-[var(--card)]/90 border border-[var(--card-border)] text-[var(--foreground)]">
        Drag to orbit · Scroll to zoom · root (0,0,0) = robot base (RGB = XYZ)
      </div>
    </div>

    <div class="flex flex-wrap items-center justify-between gap-2 text-xs text-[var(--muted-foreground)]">
      <span><strong class="text-[var(--foreground)]">{workcell}</strong> · modality: <code>{modality}</code></span>
      <span class="font-mono">{obj_count} SceneObjects · {frame_count} Frames · audit OK</span>
    </div>
  </div>

  <script>
    const SCENE = {safe_json};
    const F = SCENE.framing;
    const PRESETS = {{
      front: {{ az: -1.50, el: 0.56, dist: F.dist, target: [...F.target] }},
      diag:  {{ az: -0.82, el: 0.52, dist: F.dist * 0.96, target: [...F.target] }},
      iso:   {{ az: -0.95, el: 0.62, dist: F.dist * 1.12, target: [...F.target] }},
      top:   {{ az: -1.5708, el: 1.48, dist: F.dist * 1.08, target: [F.target[0], F.target[1], 0.0] }},
    }};
    let cam = {{ ...PRESETS.front }};
    const cv = document.getElementById("cv");
    const ctx = cv.getContext("2d");

    function dot(a, b) {{ return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }}
    function cross(a, b) {{ return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]; }}
    function norm(a) {{ const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0]/l, a[1]/l, a[2]/l]; }}
    function xform(rot, pos, v) {{
      return [
        rot[0][0]*v[0] + rot[0][1]*v[1] + rot[0][2]*v[2] + pos[0],
        rot[1][0]*v[0] + rot[1][1]*v[1] + rot[1][2]*v[2] + pos[1],
        rot[2][0]*v[0] + rot[2][1]*v[1] + rot[2][2]*v[2] + pos[2],
      ];
    }}

    function theme() {{
      const s = getComputedStyle(document.documentElement);
      const light = document.documentElement.classList.contains("light");
      return {{
        bg: light ? "#f8fafc" : "#11161f",
        grid: light ? "rgba(15,23,42,0.08)" : "rgba(226,232,240,0.09)",
        text: s.getPropertyValue("--foreground").trim() || (light ? "#0f172a" : "#e2e8f0"),
        muted: s.getPropertyValue("--muted-foreground").trim() || (light ? "#475569" : "#94a3b8"),
      }};
    }}

    function makeProjector(w, h) {{
      const ce = Math.cos(cam.el), se = Math.sin(cam.el);
      const ca = Math.cos(cam.az), sa = Math.sin(cam.az);
      const eye = [
        cam.target[0] + cam.dist * ce * ca,
        cam.target[1] + cam.dist * ce * sa,
        cam.target[2] + cam.dist * se,
      ];
      const f = norm([cam.target[0]-eye[0], cam.target[1]-eye[1], cam.target[2]-eye[2]]);
      const r = norm(cross(f, [0, 0, 1]));
      const u = cross(r, f);
      const fov = 560;
      return (pt) => {{
        const d = [pt[0]-eye[0], pt[1]-eye[1], pt[2]-eye[2]];
        const x = dot(d, r), y = dot(d, u), z = dot(d, f);
        if (z <= 0.05) return null;
        return {{ x: w * 0.5 + (x / z) * fov, y: h * 0.52 - (y / z) * fov, z }};
      }};
    }}

    function boxFaces(size, pos, rot) {{
      const hx = size[0]/2, hy = size[1]/2, hz = size[2]/2;
      const verts = [
        [-hx,-hy,-hz],[hx,-hy,-hz],[hx,hy,-hz],[-hx,hy,-hz],
        [-hx,-hy, hz],[hx,-hy, hz],[hx,hy, hz],[-hx,hy, hz],
      ].map(v => xform(rot, pos, v));
      const idx = [[0,3,2,1],[4,5,6,7],[0,1,5,4],[2,3,7,6],[0,4,7,3],[1,2,6,5]];
      const light = norm([0.35, -0.45, 0.82]);
      return idx.map(f => {{
        const pts = f.map(i => verts[i]);
        const e1 = [pts[1][0]-pts[0][0], pts[1][1]-pts[0][1], pts[1][2]-pts[0][2]];
        const e2 = [pts[2][0]-pts[0][0], pts[2][1]-pts[0][1], pts[2][2]-pts[0][2]];
        const n = norm(cross(e1, e2));
        return {{ pts, shade: 0.55 + 0.45 * Math.max(0, dot(n, light)) }};
      }});
    }}

    function cylFaces(r, len, pos, rot, segs = 14) {{
      const hz = len / 2;
      const top = [], bot = [];
      for (let i = 0; i < segs; i++) {{
        const a = (2 * Math.PI * i) / segs;
        top.push(xform(rot, pos, [r * Math.cos(a), r * Math.sin(a), hz]));
        bot.push(xform(rot, pos, [r * Math.cos(a), r * Math.sin(a), -hz]));
      }}
      const faces = [{{ pts: top, shade: 0.94 }}, {{ pts: [...bot].reverse(), shade: 0.58 }}];
      for (let i = 0; i < segs; i++) {{
        const j = (i + 1) % segs;
        faces.push({{ pts: [bot[i], bot[j], top[j], top[i]], shade: 0.68 + 0.24 * Math.cos((2*Math.PI*i)/segs + 0.6) }});
      }}
      return faces;
    }}

    function drawBoxWire(proj, size, pos, rot, strokeStyle) {{
      const hx = size[0]/2, hy = size[1]/2, hz = size[2]/2;
      const v = [
        [-hx,-hy,-hz],[hx,-hy,-hz],[hx,hy,-hz],[-hx,hy,-hz],
        [-hx,-hy, hz],[hx,-hy, hz],[hx,hy, hz],[-hx,hy, hz],
      ].map(p => proj(xform(rot, pos, p)));
      if (v.some(p => !p)) return;
      const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
      ctx.save();
      ctx.strokeStyle = strokeStyle;
      ctx.lineWidth = 1;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      for (const [a, b] of edges) {{ ctx.moveTo(v[a].x, v[a].y); ctx.lineTo(v[b].x, v[b].y); }}
      ctx.stroke();
      ctx.restore();
    }}

    function draw() {{
      const dpr = window.devicePixelRatio || 1;
      const rect = cv.getBoundingClientRect();
      if (cv.width !== Math.round(rect.width * dpr) || cv.height !== Math.round(rect.height * dpr)) {{
        cv.width = Math.round(rect.width * dpr);
        cv.height = Math.round(rect.height * dpr);
      }}
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      const w = rect.width, h = rect.height;
      const th = theme();
      const showPad = document.getElementById("chkPad").checked;
      const showFrames = document.getElementById("chkFrames").checked;
      const showKeepout = document.getElementById("chkKeepout").checked;

      ctx.fillStyle = th.bg;
      ctx.fillRect(0, 0, w, h);
      const proj = makeProjector(w, h);

      ctx.strokeStyle = th.grid;
      ctx.lineWidth = 1;
      for (let x = F.grid_min_x; x <= F.grid_max_x + 0.01; x += 0.2) {{
        const p1 = proj([x, F.grid_min_y, 0]), p2 = proj([x, F.grid_max_y, 0]);
        if (p1 && p2) {{ ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke(); }}
      }}
      for (let y = F.grid_min_y; y <= F.grid_max_y + 0.01; y += 0.2) {{
        const p1 = proj([F.grid_min_x, y, 0]), p2 = proj([F.grid_max_x, y, 0]);
        if (p1 && p2) {{ ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke(); }}
      }}

      const renderList = [];
      for (const obj of SCENE.objects) {{
        if (obj.is_keepout && !showKeepout) continue;
        const alpha = obj.is_keepout ? 0.30 : 0.92;
        const faces = obj.shape === "cylinder"
          ? cylFaces(obj.radius, obj.length, obj.pos, obj.rot)
          : boxFaces(obj.size, obj.pos, obj.rot);
        for (const f of faces) {{
          const pp = f.pts.map(proj);
          if (pp.some(p => !p)) continue;
          const depth = pp.reduce((acc, p) => acc + p.z, 0) / pp.length;
          renderList.push({{ pp, depth, rgb: obj.rgb, shade: f.shade, alpha, keepout: obj.is_keepout }});
        }}
      }}
      renderList.sort((a, b) => b.depth - a.depth);

      for (const it of renderList) {{
        const r = Math.min(255, Math.round(it.rgb[0] * it.shade));
        const g = Math.min(255, Math.round(it.rgb[1] * it.shade));
        const b = Math.min(255, Math.round(it.rgb[2] * it.shade));
        ctx.fillStyle = `rgba(${{r}},${{g}},${{b}},${{it.alpha}})`;
        ctx.strokeStyle = it.keepout ? "rgba(148,163,184,0.35)" : "rgba(15,23,42,0.35)";
        ctx.lineWidth = 0.8;
        ctx.beginPath();
        ctx.moveTo(it.pp[0].x, it.pp[0].y);
        for (let i = 1; i < it.pp.length; i++) ctx.lineTo(it.pp[i].x, it.pp[i].y);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }}

      if (showPad) {{
        for (const obj of SCENE.objects) {{
          if (obj.pad <= 0 || (obj.is_keepout && !showKeepout)) continue;
          const sz = obj.shape === "cylinder"
            ? [2 * (obj.radius + obj.pad), 2 * (obj.radius + obj.pad), obj.length + 2 * obj.pad]
            : obj.size.map(s => s + 2 * obj.pad);
          drawBoxWire(proj, sz, obj.pos, obj.rot, "rgba(245, 158, 11, 0.72)");
        }}
      }}

      // Robot base keep-clear cylinder
      const kb = SCENE.robot_base_keepout;
      const ringBot = [], ringTop = [];
      for (let i = 0; i <= 20; i++) {{
        const a = (2 * Math.PI * i) / 20;
        const x = kb.center_xy[0] + kb.radius_m * Math.cos(a);
        const y = kb.center_xy[1] + kb.radius_m * Math.sin(a);
        ringBot.push(proj([x, y, 0.002]));
        ringTop.push(proj([x, y, kb.z_top_m]));
      }}
      if (!ringBot.some(p => !p) && !ringTop.some(p => !p)) {{
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ringBot.forEach((p, i) => i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y));
        ctx.stroke();
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ringTop.forEach((p, i) => i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y));
        ctx.stroke();
        ctx.setLineDash([]);
      }}

      // Root XYZ axes
      const o = proj([0, 0, 0.003]);
      if (o) {{
        for (const [x, y, z, c, lbl] of [[0.18,0,0.003,"#ef4444","+X"],[0,0.18,0.003,"#22c55e","+Y"],[0,0,0.18,"#3b82f6","+Z"]]) {{
          const ep = proj([x, y, z]);
          if (!ep) continue;
          ctx.strokeStyle = c; ctx.lineWidth = 2;
          ctx.beginPath(); ctx.moveTo(o.x, o.y); ctx.lineTo(ep.x, ep.y); ctx.stroke();
          ctx.fillStyle = c; ctx.font = "bold 11px monospace";
          ctx.fillText(lbl, ep.x + 3, ep.y + 3);
        }}
      }}

      if (showFrames) {{
        ctx.font = "11px monospace";
        for (const fr of SCENE.frames) {{
          const p = proj(fr.pos);
          if (!p) continue;
          ctx.fillStyle = "#ec4899";
          ctx.beginPath(); ctx.arc(p.x, p.y, 3.2, 0, Math.PI * 2); ctx.fill();
          ctx.fillStyle = th.text;
          ctx.fillText(fr.name, p.x + 6, p.y - 4);
        }}
      }}

      ctx.font = "11px sans-serif";
      ctx.fillStyle = th.muted;
      for (const obj of SCENE.objects) {{
        if (obj.category === "static_environment") continue;
        const zOff = obj.shape === "cylinder" ? obj.length * 0.6 : obj.size[2] * 0.6;
        const pp = proj([obj.pos[0], obj.pos[1], obj.pos[2] + zOff + 0.02]);
        if (pp) ctx.fillText(obj.name, pp.x - 24, pp.y);
      }}
    }}

    let dragging = false, lx = 0, ly = 0;
    cv.addEventListener("pointerdown", e => {{ dragging = true; lx = e.clientX; ly = e.clientY; cv.setPointerCapture(e.pointerId); }});
    cv.addEventListener("pointermove", e => {{
      if (!dragging) return;
      cam.az -= (e.clientX - lx) * 0.008;
      cam.el = Math.max(0.12, Math.min(1.52, cam.el + (e.clientY - ly) * 0.008));
      lx = e.clientX; ly = e.clientY;
      draw();
    }});
    cv.addEventListener("pointerup", () => {{ dragging = false; }});
    cv.addEventListener("wheel", e => {{
      e.preventDefault();
      cam.dist = Math.max(0.5, Math.min(6.0, cam.dist * (1 + e.deltaY * 0.001)));
      draw();
    }}, {{ passive: false }});
    document.querySelectorAll(".preset-btn").forEach(b => b.addEventListener("click", () => {{ cam = {{ ...PRESETS[b.dataset.preset] }}; draw(); }}));
    ["chkPad", "chkFrames", "chkKeepout"].forEach(id => document.getElementById(id).addEventListener("change", draw));
    window.addEventListener("resize", draw);
    window.addEventListener("themechange", draw);
    draw();
  </script>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------

def _load_json(path: str) -> dict[str, Any]:
  with open(path, "r", encoding="utf-8") as f:
    return json.load(f)


def main(argv: Sequence[str] | None = None) -> int:
  parser = argparse.ArgumentParser(
      description="Zero-dependency Intrinsic Core workcell digital twin builder & auditor."
  )
  sub = parser.add_subparsers(dest="cmd", required=True)

  p_scan = sub.add_parser("plan-scan", help="Plan reach-checked wrist camera dome/arc scan poses.")
  p_scan.add_argument(
      "--roi",
      nargs=6,
      type=float,
      required=True,
      metavar=("XMIN", "XMAX", "YMIN", "YMAX", "ZMIN", "ZMAX"),
      help="Workspace ROI bounds in meters in root frame.",
  )
  p_scan.add_argument("--radius", type=float, default=0.55, help="Camera standoff radius in meters.")
  p_scan.add_argument(
      "--elevations",
      nargs="+",
      type=float,
      default=[35.0, 65.0],
      help="Elevation ring angles in degrees (0, 90].",
  )
  p_scan.add_argument("--azimuths", type=int, default=4, help="Azimuth viewpoints per ring.")
  p_scan.add_argument("--azimuth-start", type=float, default=0.0, help="Starting azimuth in degrees.")
  p_scan.add_argument("--azimuth-span", type=float, default=360.0, help="Azimuth arc span in degrees.")
  p_scan.add_argument("--min-safe-z", type=float, default=0.15, help="Minimum camera Z height in meters.")
  p_scan.add_argument("--min-reach", type=float, default=0.15, help="Minimum distance from robot base (m).")
  p_scan.add_argument("--max-reach", type=float, default=0.90, help="Maximum distance from robot base (m).")

  p_bp = sub.add_parser("backproject", help="Back-project calibrated RGB-D pixel/mask samples into root.")
  p_bp.add_argument("--input", required=True, help="JSON file with intrinsics, root_t_camera, and samples.")

  p_tri = sub.add_parser("triangulate", help="Triangulate 3D root point from >= 2 calibrated RGB views.")
  p_tri.add_argument("--input", required=True, help="JSON file with 'observations' list.")

  p_aud = sub.add_parser("audit", help="Audit scene_manifest.json against Intrinsic Core hygiene rules.")
  p_aud.add_argument("--manifest", required=True, help="Path to scene_manifest.json.")

  p_bld = sub.add_parser("build", help="Generate SceneObject SDF/STL folders and .updates.pbtxt.")
  p_bld.add_argument("--manifest", required=True, help="Path to scene_manifest.json.")
  p_bld.add_argument("--out", required=True, help="Output directory for digital twin bundle.")

  p_prv = sub.add_parser("preview", help="Render an interactive 3D HTML5 Canvas preview from scene_manifest.json.")
  p_prv.add_argument("--manifest", required=True, help="Path to scene_manifest.json.")
  p_prv.add_argument("--out", default=None, help="Optional output .html path (prints HTML to stdout if omitted).")

  args = parser.parse_args(argv)

  if args.cmd == "plan-scan":
    res = plan_wrist_scan_poses(
        args.roi,
        radius_m=args.radius,
        elevations_deg=args.elevations,
        azimuths=args.azimuths,
        azimuth_start_deg=args.azimuth_start,
        azimuth_span_deg=args.azimuth_span,
        min_safe_z_m=args.min_safe_z,
        min_reach_m=args.min_reach,
        max_reach_m=args.max_reach,
    )
    print(json.dumps(res, indent=2))
    return 0

  if args.cmd == "backproject":
    data = _load_json(args.input)
    pose = data["root_t_camera"]
    res = backproject_rgbd_samples(
        data["intrinsics"],
        pose["position"],
        pose["quaternion_xyzw"],
        data["samples"],
        min_depth_m=float(data.get("min_depth_m", 0.05)),
        max_depth_m=float(data.get("max_depth_m", 3.0)),
        outlier_trim_fraction=float(data.get("outlier_trim_fraction", 0.05)),
    )
    print(json.dumps(res, indent=2))
    return 0

  if args.cmd == "triangulate":
    data = _load_json(args.input)
    res = triangulate_multi_view_point(data["observations"])
    print(json.dumps(res, indent=2))
    return 0

  if args.cmd == "audit":
    manifest = _load_json(args.manifest)
    report = audit_scene_manifest(manifest)
    print(json.dumps(dataclasses.asdict(report), indent=2))
    return 0 if report.ok else 1

  if args.cmd == "build":
    manifest = _load_json(args.manifest)
    res = build_digital_twin_bundle(manifest, args.out)
    print(json.dumps(res, indent=2))
    return 0

  if args.cmd == "preview":
    manifest = _load_json(args.manifest)
    html = render_preview_html(manifest)
    if args.out:
      out_file = pathlib.Path(args.out)
      out_file.parent.mkdir(parents=True, exist_ok=True)
      out_file.write_text(html, encoding="utf-8")
      print(json.dumps({"preview_html": str(out_file)}, indent=2))
    else:
      print(html)
    return 0

  return 2


if __name__ == "__main__":
  sys.exit(main())
