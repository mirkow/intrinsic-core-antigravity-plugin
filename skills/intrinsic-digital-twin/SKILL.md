---
name: intrinsic-digital-twin
description: >-
  Builds, audits, and exports Intrinsic Core workcell digital twins
  (SceneObject SDF + visual/collision meshes + ObjectWorldUpdates .updates.pbtxt)
  from a wrist-mounted RGB-D or RGB camera (MOVING_CAMERA) or user-provided
  cell photos using the Antigravity multimodal agent, optional on-cluster SAM 3
  masks, and digital_twin_builder.py. Use whenever reconstructing or updating a
  robotic workcell scene, table, fixtures, keep-out zones, or workpieces in
  ObjectWorld and Gazebo (--operation_mode=sim). Don't use for non-Intrinsic
  CAD/Blender modeling or general photogrammetry.
---

# Intrinsic Core Workcell Digital Twin Builder

Create physically valid, meter-scale Intrinsic Core digital twins (`SceneObject` SDF + `.stl`/optional CAD + `ObjectWorldUpdates` `.updates.pbtxt`) using a lean 4-step pipeline powered by the **Antigravity multimodal agent** (inspecting images via `read_file`), optional on-cluster **SAM 3** (`nvidia_pose_estimator_service`), and the zero-dependency helper [`digital_twin_builder.py`](scripts/digital_twin_builder.py). No external cloud VLM API keys, COLMAP, Open3D, or heavy external 3D stacks are required.

Read [`references/reconstruction_and_scene_objects.md`](references/reconstruction_and_scene_objects.md) for the `scene_manifest.json` schema, SBL capture snippet, SAM 3 mask-to-box pattern, `ObjectWorldUpdates` layout, and troubleshooting table.

## 1. Choose Input Modality & Preflight Gate

| Modality (`modality`) | When to Use | Prerequisite Before Modeling | Default Obstacle Padding |
| :--- | :--- | :--- | :--- |
| **`wrist_rgbd`** | Calibrated wrist RGB-D (`MOVING_CAMERA` + `PIXEL_DEPTH`) | Verify `flange_t_camera` `< 1.0 px` / `< 1.0 mm` ([`intrinsic-camera-calibration`](../intrinsic-camera-calibration/SKILL.md)) | `+5 mm` (`0.005 m`) |
| **`wrist_rgb`** | Calibrated wrist RGB-only (`MOVING_CAMERA`) | Verify `flange_t_camera` `< 1.0 px` / `< 1.0 mm` & camera intrinsics `K` | `+10 mm` (`0.010 m`) |
| **`user_photos`** | `1–5+` handheld/smartphone cell photos (offline) | Obtain `1–2` known meter-scale anchors from the user (e.g., table dimensions & robot base offset) | `+25 mm` (`0.025 m`) |

- **Physical robot safety** ([`intrinsic_force_safety.md`](../../rules/intrinsic_force_safety.md)): Never execute a wrist scan on `--operation_mode=real` without explicit operator approval, conservative velocity limits, and a verified collision-free scan envelope.

## 2. Step 1 — Acquire Images

- **Wrist Camera (`wrist_rgbd` / `wrist_rgb`)**:
  1. Generate `4–8` reach-checked dome/arc look-at poses around the workcell ROI:
     ```bash
     python skills/intrinsic-digital-twin/scripts/digital_twin_builder.py plan-scan \
       --roi -0.45 0.45 0.15 0.85 0.0 0.30 --radius 0.55 --elevations 35 65 --azimuths 4
     ```
  2. Move to each reachable viewpoint via collision-checked `ai.intrinsic.move_robot`, wait for `"intrinsic.is_settled"`, record `root_t_camera` from `ObjectWorld` (using the optical `sensor` frame), and capture RGB (+ `float32` meter `PIXEL_DEPTH` for RGB-D).
  3. Save each capture locally (e.g., `scan/view_00.png` + `scan/captures.json`) and **evict consumed Zenoh KVStore `capture_results/*` keys inside `try...finally`** ([`intrinsic-perception-pose`](../intrinsic-perception-pose/SKILL.md)).
- **User Cell Photos (`user_photos`)**:
  1. Inspect all user-provided photos directly via `read_file`.
  2. Confirm photo coverage (ideally `1` wide overview + `2–4` angled views showing the robot base, tabletop, fixtures, and walls/barriers). If scale or robot-base placement is ambiguous, ask the user for `1–2` simple tape-measure dimensions rather than guessing silently.

## 3. Step 2 — Measure & Author `scene_manifest.json`

Inspect the captured images or user photos via `read_file` and classify every workcell element into `static_environment` (table, pedestal, walls, safety keep-outs), `fixtures` (vises, nests, bins, feeders), `workpieces` (movable parts), and named `frames` (e.g., `table_datum`, `fixture_origin`, `view_pose`). **Never include the robot arm or gripper as static geometry**—reuse their catalog `intrinsic_scene_object` assets.

- **`wrist_rgbd` (Direct Depth Back-Projection or On-Cluster SAM 3)**:
  - Pick 2D `[u, v]` corners/surfaces in `read_file` (or query already-deployed **SAM 3** in `nvidia_pose_estimator_service` with text prompts like `"bench vise"`, `"parts bin"` to get 2D mask pixels), then run:
    ```bash
    python skills/intrinsic-digital-twin/scripts/digital_twin_builder.py backproject --input rgbd_samples.json
    ```
    to obtain exact metric 3D `root` coordinates and fitted bounding box center/extents.
- **`wrist_rgb` (Calibrated Multi-View Ray Triangulation)**:
  - Pick matching 2D `[u, v]` object corners across `>= 2` wide-baseline wrist views and run:
    ```bash
    python skills/intrinsic-digital-twin/scripts/digital_twin_builder.py triangulate --input ray_observations.json
    ```
    checking that RMS reprojection error is `< 3–5 px` and 3D ray miss distance is `< 0.01 m`.
- **`user_photos` (Anchored Parametric Modeling)**:
  - Place clean `box` / `cylinder` primitives directly in robot `root` (`+Z` up, robot base center at `(0, 0, 0)`) using the user's confirmed scale anchor (`scale_anchor` field required in `scene_manifest.json`).
- **Existing CAD**: If the user already has a meter-scale `.stl` or `.glb` for a fixture or workpiece, reference it via `"mesh_path"` in `scene_manifest.json` instead of re-modeling it.

## 4. Step 3 — Audit & Build Intrinsic Core Assets

1. **Audit strict SI & safety invariants**:
   ```bash
   python skills/intrinsic-digital-twin/scripts/digital_twin_builder.py audit --manifest scene_manifest.json
   ```
   Rejects millimeter-scaled dimensions (`> 10 m` triggers `Large volume mesh detected` in Intrinsic Core), unnormalized quaternions, robot-base keep-clear overlaps, missing photo scale anchors, or non-positive masses.
2. **Generate `SceneObject` SDF + `.stl` + `ObjectWorldUpdates`**:
   ```bash
   python skills/intrinsic-digital-twin/scripts/digital_twin_builder.py build \
     --manifest scene_manifest.json --out build/digital_twin
   ```
   Emits flat `<out>/scene_objects/<name>/` directories (`<name>.sdf`, `<name>_visual.stl`, `<name>_collision.stl` or analytic `<box>`/`<cylinder>` with modality collision padding applied, positive-definite inertia, root entity `parent_t_this = identity`) plus `<out>/digital_twin.updates.pbtxt`.

## 5. Step 4 — Interactive 3D Visual Check, Gazebo Sim & Optional F/T Datum Lock

1. **Interactive 3D Visual Check (`preview` -> inline `<agent-embed>`)**:
   - Render a self-contained 3D orbitable HTML5 Canvas preview from the audited manifest:
     ```bash
     python skills/intrinsic-digital-twin/scripts/digital_twin_builder.py preview \
       --manifest scene_manifest.json --out build/digital_twin/digital_twin_preview.html
     ```
   - Inside Antigravity, write the generated HTML as a user-facing artifact (`UserFacing: true`, `RequestFeedback: false`) and embed it inline (`<agent-embed src="file:///.../digital_twin_preview.html"></agent-embed>`) so the user can orbit/zoom and confirm object placement, orientations, `+5..25 mm` collision padding wireframes, robot-base keep-clear margin, and named frames against the source photos before touching Gazebo or hardware.
2. **Gazebo Simulation Verification**:
   - Inspect/clear any stale `world_updates/*.pbtxt` overrides from `WorldSyncer` that might shadow updated `SceneObject` templates.
   - Load the twin in Gazebo (`--operation_mode=sim`, passing `start_from_world_state=worlds.EditWorldId.BELIEF` after `solution.world` updates), check `world` logs for `Large volume mesh detected` or `Root entity ... has parent_t_this`, and run a collision-checked `move_robot` check (planning time `< 1–2 s`).
3. **Optional Hardware Refinement**: On a physical cell with a wrist F/T sensor, execute a gentle `5 N` `move_to_contact` touch-off on the tabletop/fixture datum ([`intrinsic-ft-control`](../intrinsic-ft-control/SKILL.md)) to tighten Z-height accuracy to `< 1.5 mm` before reducing obstacle padding, and register movable workpieces with `ioc_train_service` ([`intrinsic-perception-pose`](../intrinsic-perception-pose/SKILL.md)).

## Verification Checklist

- [ ] Wrist modes verified `flange_t_camera` calibration (`< 1 px` / `< 1 mm`) and evicted KVStore `capture_results/*` keys; photo mode recorded explicit `scale_anchor`.
- [ ] Robot arm and end-effector excluded from reconstructed static obstacles.
- [ ] `digital_twin_builder.py audit` passed with zero errors (strict meters, unit quaternions, robot base clearance, positive inertia, modality collision padding).
- [ ] Interactive 3D HTML preview (`digital_twin_builder.py preview`) rendered and visually compared against source photos/wrist captures (and embedded via `<agent-embed>` in Antigravity).
- [ ] Every generated `SceneObject` keeps root entity `parent_t_this = identity`, with world placement exclusively in `digital_twin.updates.pbtxt`.
- [ ] Verified in Gazebo (`--operation_mode=sim`) with clean `world` logs and fast (`< 2 s`) collision-free `move_robot` planning.
