# Digital Twin Reconstruction, `scene_manifest.json` & Intrinsic Core `SceneObject` Reference

## 1. Wrist-Camera Capture & KVStore Hygiene (`wrist_rgbd` / `wrist_rgb`)

When capturing a 4–8 pose dome/arc scan with a wrist-mounted camera (`MOVING_CAMERA`), use `digital_twin_builder.py plan-scan` to generate reachable look-at poses, then execute each pose with collision-checked motion and clean KVStore eviction:

```python
from intrinsic.solutions import deployments, worlds
from intrinsic.math.python import data_types

# Connect to local gateway (never pass org/project/cluster with localhost:17080):
solution = deployments.connect(address="localhost:17080")
world = solution.world
cam_obj = world.wrist_camera          # Replace with actual camera object name
sensor_node = cam_obj.sensor          # Optical sensor frame (+Z forward, +Y down, +X right)

# At each settled waypoint i (after move_robot + IsTrue("intrinsic.is_settled")):
root_t_cam = world.get_transform(world.root, sensor_node)
# Record root_t_cam translation [x, y, z] and quaternion [qx, qy, qz, qw] into captures.json
# Always delete capture_results/<key> from Zenoh KVStore inside try...finally!
```

### Coordinate & Intrinsics Pitfalls
- **Optical Frame Convention**: `plan-scan`, `backproject`, and `triangulate` use the standard OpenCV optical camera frame (`+Z` forward out of lens, `+X` right, `+Y` down). Always query `world.get_transform(world.root, cam_obj.sensor)` (the optical sensor frame, not the camera mounting housing!).
- **OpenCV Distortion Order**: If undistorting pixels before `backproject` or `triangulate`, recall that Intrinsic's `_camera_utils.extract_distortion_params` reverses thin-prism coefficients (`s4..s1` vs. OpenCV's `s1..s4`); build distortion vectors explicitly from `DistortionParams` fields ([`nvidia_pose_estimator_and_cameras.md`](../../intrinsic-perception-pose/references/nvidia_pose_estimator_and_cameras.md)).
- **Depth Map Units**: Ensure depth values passed to `backproject` are in **meters** (`float32` `PIXEL_DEPTH` from `CameraService`, or convert 16-bit millimeter PNGs via `depth_m = depth_mm / 1000.0`). Filter out `depth <= 0.0` and `depth > 2.5 m` (typical tabletop noise floor/ceiling).

---

## 2. Optional On-Cluster SAM 3 Mask-to-Box Workflow (`wrist_rgbd`)

If `nvidia_pose_estimator_service` (with `sam3_model_data_asset`) is already deployed on the Intrinsic Core cluster (`intrinsic-perception-pose`), you can avoid manually picking object corners on RGB-D frames:

1. Prompt SAM 3 with a short text label for each fixture/obstacle (`"bench vise"`, `"blue parts bin"`, `"aluminum fixture plate"`).
2. Subsample `50–300` interior pixels `(u, v)` from the returned 2D binary mask (erode the mask border by `3–5 px` first so depth-discontinuity flying pixels on edges are excluded!).
3. Read each sampled pixel's meter depth `depth_m` and write `rgbd_samples.json`:
   ```json
   {
     "intrinsics": {"fx": 610.0, "fy": 610.0, "cx": 320.0, "cy": 240.0},
     "root_t_camera": {
       "position": [0.45, 0.0, 0.65],
       "quaternion_xyzw": [0.70710678, 0.70710678, 0.0, 0.0]
     },
     "samples": [
       {"u": 310.0, "v": 235.0, "depth_m": 0.58},
       {"u": 340.0, "v": 250.0, "depth_m": 0.52}
     ],
     "outlier_trim_fraction": 0.05
   }
   ```
4. Run `digital_twin_builder.py backproject --input rgbd_samples.json` to get trimmed 3D `root` points plus a fitted axis-aligned bounding box (`center_xyz`, `size_xyz`, `min_xyz`, `max_xyz`) ready to copy directly into `scene_manifest.json`.

---

## 3. Calibrated Multi-View Ray Triangulation (`wrist_rgb`)

When the wrist camera has **RGB only** (no depth sensor), pick the same physical corner (e.g., front-left top corner of a vise or table edge) across `2–4` wrist views separated by `>= 15°–30°` viewing angle, and write `ray_observations.json`:

```json
{
  "observations": [
    {
      "view_id": "view_00",
      "intrinsics": {"fx": 610.0, "fy": 610.0, "cx": 320.0, "cy": 240.0},
      "root_t_camera": {
        "position": [0.10, -0.35, 0.60],
        "quaternion_xyzw": [0.85, 0.25, -0.15, -0.44]
      },
      "pixel_uv": [318.0, 242.0]
    },
    {
      "view_id": "view_01",
      "intrinsics": {"fx": 610.0, "fy": 610.0, "cx": 320.0, "cy": 240.0},
      "root_t_camera": {
        "position": [0.55, 0.30, 0.60],
        "quaternion_xyzw": [-0.30, 0.80, -0.45, 0.25]
      },
      "pixel_uv": [290.0, 255.0]
    }
  ]
}
```

Run `digital_twin_builder.py triangulate --input ray_observations.json`. Accept points with `rms_reprojection_error_px <= 5.0` and `mean_ray_distance_m <= 0.015`. Measure `2–4` opposing corners of a table/fixture to recover exact `center_xyz`, `size_xyz`, and yaw angle in `root`.

---

## 4. User-Provided Cell Photos (`user_photos`)

When no robot camera is connected yet, ask the user for:
1. **`1–5` photos**: Ideally 1 wide overview showing the entire table + robot base + safety barriers, plus 2–3 angled closer views of fixtures/bins.
2. **`1–2` physical scale & frame anchors** (never invent global scale silently!):
   - *Best*: Known robot model (e.g., UR5e base diameter `0.149 m`, UR10e `0.190 m`) + **tabletop width × depth** (e.g., `1.20 m × 0.80 m`) + **robot base offset from front/left table edges** (and pedestal height if raised above tabletop).
   - *Alternative*: Any visible calibration board (ChArUco / AprilTag in meters) or standard 80/20 aluminum extrusion (`0.040 m` or `0.045 m` profile width).
3. Record the confirmed measurement in `scene_manifest.json` under `"scale_anchor"` (required by `audit` in `user_photos` mode). `digital_twin_builder.py build` automatically applies `+25 mm` (`0.025 m`) collision padding to `static_environment` and `fixture` obstacles in `user_photos` mode so planning stays conservatively collision-free until verified on hardware.

---

## 5. Canonical `scene_manifest.json` Schema

```json
{
  "workcell_name": "ur5e_assembly_cell",
  "modality": "user_photos",
  "scale_anchor": "User tape measure: 1.20m x 0.80m optical table; UR5e base centered 0.20m from rear edge, tabletop Z=0.0m",
  "robot_base_keepout": {
    "center_xy": [0.0, 0.0],
    "radius_m": 0.10,
    "z_min_m": 0.01,
    "z_max_m": 0.40
  },
  "objects": [
    {
      "name": "worktable",
      "category": "static_environment",
      "shape": "box",
      "size_xyz": [1.20, 0.80, 0.05],
      "pose_in_root": {
        "position": [0.0, 0.20, -0.025],
        "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]
      },
      "static": true,
      "rgba": [0.72, 0.74, 0.78, 1.0],
      "padding_m": 0.0
    },
    {
      "name": "bench_vise",
      "category": "fixture",
      "shape": "box",
      "size_xyz": [0.16, 0.22, 0.11],
      "pose_in_root": {
        "position": [0.28, 0.35, 0.055],
        "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]
      },
      "static": true,
      "mass_kg": 6.5,
      "rgba": [0.20, 0.35, 0.65, 1.0]
    },
    {
      "name": "cylindrical_peg_bin",
      "category": "fixture",
      "shape": "cylinder",
      "radius_m": 0.08,
      "length_m": 0.12,
      "pose_in_root": {
        "position": [-0.30, 0.32, 0.06],
        "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]
      },
      "static": true
    },
    {
      "name": "target_bracket",
      "category": "workpiece",
      "shape": "box",
      "size_xyz": [0.08, 0.05, 0.03],
      "pose_in_root": {
        "position": [0.28, 0.35, 0.125],
        "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]
      },
      "static": false,
      "mass_kg": 0.25,
      "mesh_path": "optional/path/to/bracket.stl"
    }
  ],
  "frames": [
    {
      "name": "table_datum",
      "parent": "root",
      "pose_in_parent": {
        "position": [0.0, 0.35, 0.0],
        "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]
      }
    },
    {
      "name": "vise_approach_view",
      "parent": "root",
      "pose_in_parent": {
        "position": [0.28, 0.35, 0.55],
        "quaternion_xyzw": [1.0, 0.0, 0.0, 0.0]
      }
    }
  ]
}
```

### Field Rules
- **`modality`**: `"wrist_rgbd"` (default padding `+0.005 m`), `"wrist_rgb"` (`+0.010 m`), or `"user_photos"` (`+0.025 m`).
- **`category`**: `"static_environment"`, `"fixture"`, or `"workpiece"`. Default padding applies to `static_environment` and `fixture` obstacles unless `"padding_m"` is explicitly set (e.g., set `"padding_m": 0.0` on a tabletop whose top surface is locked at `z = 0.0` so the robot base mount isn't inflated upward!). Workpieces default to `0.0 m` padding so gripper fingers and fixtures mate cleanly.
- **`shape`**: `"box"` (`size_xyz`), `"cylinder"` (`radius_m`, `length_m`), or `"mesh"` (requires `"mesh_path"` + `"size_xyz"` bounding box in meters for auditing and fallback inertia).

---

## 6. Intrinsic Core `SceneObject` & `ObjectWorldUpdates` Conventions

`digital_twin_builder.py build` produces a flat layout compatible with `intrinsic_scene_object` packages and Gazebo `--operation_mode=sim`:

```text
build/digital_twin/
├── digital_twin.updates.pbtxt       # ObjectWorldUpdates (placement + named frames)
├── manifest_report.json             # Provenance, scale anchor, padding, audit summary
└── scene_objects/
    ├── worktable/
    │   ├── worktable.sdf            # Root link at identity; model:// URIs; analytic collision
    │   └── worktable_visual.stl     # Clean meter-scale mesh for rendering
    └── bench_vise/
        ├── bench_vise.sdf
        └── bench_vise_visual.stl
```

### Key Platform Invariants
1. **Root Entity Transform Rule**: Inside `<name>.sdf`, the root `<link>` pose is **always identity (`0 0 0 0 0 0`)**. Intrinsic Core ignores non-identity `parent_t_this` placed on a `SceneObject`'s root entity (`Root entity <name> has parent_t_this which will be ignored`). All world poses live in `digital_twin.updates.pbtxt` (`UpdateTransformRequest` / `CreateObjectRequest.ref_t_object`).
2. **Stale `WorldSyncer` Overrides**: If updated `.sdf` / `.stl` assets appear ignored at runtime, inspect and clear stale override files in `world_updates/*.pbtxt` (`entity_properties.pbtxt`, `object_properties.pbtxt`), which `WorldSyncer` applies on top of base `SceneObject` templates.
3. **Syncing Belief World to Gazebo**: After applying `ObjectWorldUpdates` to `solution.world`, invoke `solution.executive.run(tree, start_from_world_state=worlds.EditWorldId.BELIEF)` so Gazebo (`sim_world`) mirrors the updated twin.

---

## 7. Interactive 3D Visual Preview (`digital_twin_builder.py preview`)

Before loading a newly authored twin into Gazebo or running robot motion, generate an interactive 3D orbitable HTML5 Canvas viewer directly from `scene_manifest.json`:

```bash
python skills/intrinsic-digital-twin/scripts/digital_twin_builder.py preview \
  --manifest scene_manifest.json --out build/digital_twin/digital_twin_preview.html
```

- Resolves full 3D quaternions (`box`, `cylinder`, `mesh`), modality collision padding wireframes, robot-base keep-clear cylinder, and parented frames in `root` coordinates, with auto-framed **Front / Diagonal / Isometric / Top-Down** presets.
- **In Antigravity sessions**: Write the HTML into the conversation's artifact directory via the native `write_file` tool (with `ArtifactMetadata: {UserFacing: true, RequestFeedback: false}`—not only via shell stdout, which skips artifact registration) and embed `<agent-embed src="file:///.../digital_twin_preview.html"></agent-embed>` in chat so the user can visually compare the 3D scene against their photos or wrist captures.

---

## 8. Troubleshooting Decision Tree

| Symptom | Root Cause | Fix |
| :--- | :--- | :--- |
| `Large volume mesh detected` or `move_robot` stalls `> 5 s` | Mesh exported in millimeters (`1000x` too large -> `1e9x` volume) | Run `digital_twin_builder.py audit`; rescale CAD mesh by `0.001` into meters. |
| Object spawns at `(0, 0, 0)` despite pose in `.sdf` | Pose was placed on root entity inside `SceneObject` instead of `ObjectWorldUpdates` | Keep `.sdf` root pose at `0 0 0 0 0 0` and place via `digital_twin.updates.pbtxt`. |
| Updated fixture dimensions ignored after redeploy | Stale `world_updates/*.pbtxt` from `WorldSyncer` shadowing base asset | Inspect/remove stale entries in `world_updates/*.pbtxt` and resync. |
| `triangulate` returns huge `rms_reprojection_error_px` (`> 10 px`) | Narrow baseline (`< 10°`), wrong corner correspondence, or camera housing frame used instead of `sensor` optical frame | Use `cam_obj.sensor` transform, verify `flange_t_camera` calibration, and pick views `>= 20°` apart. |
| `backproject` box inflated by `5–15 cm` | SAM 3 mask included background edge flying pixels | Erode 2D mask by `3–5 px` and set `"outlier_trim_fraction": 0.05` (5% percentile trim). |
| Robot immediately reports initial collision in Gazebo | Worktable or obstacle box overlaps robot base cylinder at `(0, 0, z)` (often from `+25 mm` padding inflating tabletop upward into base) | Set `"padding_m": 0.0` on the mounting tabletop (`z_top <= 0.0`) and verify `robot_base_keepout` passes `audit`. |
