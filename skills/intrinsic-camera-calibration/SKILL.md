---
name: intrinsic-camera-calibration
description: >-
  Calibrates eye-to-hand (STATIONARY_CAMERA) and eye-in-hand (MOVING_CAMERA)
  cameras to robot arms on Intrinsic Core using CalibrationService and the 5
  Behavior Tree calibration skills, persists extrinsics to ObjectWorldUpdates
  (.updates.pbtxt), and cross-checks visual extrinsics via force-torque datum
  touch-off. Use whenever calibrating camera intrinsics/extrinsics, validating
  camera-to-robot transforms before vision-guided grasping or F/T insertion, or
  fixing millimeter offsets between perceived poses and physical contact. Don't
  use for non-Intrinsic camera calibration.
---

# Intrinsic Core Camera-to-Robot Calibration & F/T Datum Verification

Sub-millimeter camera-to-robot calibration (`base_t_camera` or `flange_t_camera`) is mandatory before combining 3D vision with force-torque contact: an extrinsic bias exceeding `1–2 mm` causes chamfer misses, finger collisions, or high orthogonal moments during `move_to_contact`. Read [`references/calibration_and_pbtxt_persistence.md`](references/calibration_and_pbtxt_persistence.md) for full `CalibrationService` RPC details and `ObjectWorldUpdates` persistence code.

## 1. Execute the 5-Skill SBL Calibration Pipeline (or 5-Stage `CalibrationService`)

In Behavior Trees (`intrinsic.solutions`), run the five coordinated skills under `skills.ai.intrinsic`:

1. **`sample_calibration_poses`**: Generates collision-free `GeometricConstraint` waypoints via `randomized_box_params` (`sample_box_halfsize` around `calibration_object` with varied roll/tilt; note look-at tracking stays active even when random X/Y tilt is `0°`) or `pre_calibration_params` (small safe offsets when initial extrinsics are rough).
2. **`initialize_calibration`**: Resets `CalibrationService` state, clears `calibration/sessions/**` keys in Zenoh KVStore, and enables `skip_undistortion = true`.
   - **4-slot SDK requirement**: Populate all four camera equipment slots (`camera_1=cam, camera_2=cam, camera_3=cam, camera_4=cam` for single-camera calibration; the skill deduplicates automatically).
   - **Strict meter units**: Specify `CharucoPattern` `square_length` and `marker_length` in **meters** (`0 < marker_length < square_length`, e.g., `0.020` for `20 mm`, never `20.0`, which scales `base_t_camera` by `1000x`!).
3. **`collect_calibration_data`**: Moves to each reachable waypoint, waits for settling, synchronizes `base_t_flange` in `ObjectWorld`, calls `CalibrationService/CaptureData` (`>= 10` non-collinear ChArUco corners required per frame, `kMaxCalibrationDataPoints = 100` hard cap), and returns to the initial joint pose. Unreachable transitions are silently skipped—verify `>= 3` valid non-coplanar pose pairs (`>= 12–20` recommended for sub-mm accuracy).
4. **`calibrate_camera_to_robot`**: Solves `STATIONARY_CAMERA` or `MOVING_CAMERA` extrinsics (`AUTO`/`NONLINEAR` simultaneous solvers or `TSAI`/`PARK`/`DANIILIDIS` $AX=XB$ solvers) and updates the live belief world (`"world"`).
   - **Multi-sensor RGB-D rule**: Never pass `calibrate_intrinsics = true` on multi-sensor cameras (`sensors().size() > 1`, e.g. Orbbec RGB-D); calibrate extrinsics only using factory intrinsics.
5. **Gate before `save_calibration_result` + Persist to `.updates.pbtxt`**:
   - Call `CalibrationService/Validate` (or enforce `translation_root_mean_square_error_threshold <= 0.001` m and `rotation_root_mean_square_error_threshold <= 0.5` deg). **Require `rms_error_2d < 1.0 px` and `mean_error_3d < 1.0 mm`** before calling `save_calibration_result` (prune high-error outliers with `DeleteCapture` first).
   - `Save` updates `"init_world"` in cluster memory **only**—export the calibrated `parent_t_camera` into your solution's `camera_mount.updates.pbtxt` (`ObjectWorldUpdates`) so redeploys preserve calibration (see [`references/calibration_and_pbtxt_persistence.md`](references/calibration_and_pbtxt_persistence.md)).

## 2. Closed-Loop F/T Datum Touch-Off Cross-Check

After saving visual extrinsics on a cell with a wrist F/T sensor, run a physical touch-off audit before production insertion:
1. Localize a flat datum surface or calibration block via `capture_images` + `estimate_pose` (`z_vision` in `root`).
2. Move to `z_vision + 0.02` m standoff (`LINEAR`) and execute `move_to_contact` (`5.0 N` along tool `+Z`, [`intrinsic-ft-control`](../intrinsic-ft-control/SKILL.md)).
3. Read settled TCP `z_ft` in `ObjectWorld`: `|z_ft - z_vision|` should be `< 1.5 mm` (on real hardware) or `< 2.5 mm` (with depth sensor noise). If a systematic Z bias remains while XY is sharp, inspect TCP tool-length offset (`flange_t_tcp`) vs. `base_t_camera` pitch before retuning force skills.

## Verification Checklist

- [ ] `CharucoPattern` `square_length` and `marker_length` specified in **meters** (`0 < marker_length < square_length`).
- [ ] All 4 `camera_1..4` slots populated; `calibrate_intrinsics = false` on multi-sensor RGB-D cameras.
- [ ] Validation passes **`rms_error_2d < 1.0 px`** and **`mean_error_3d < 1.0 mm`** across `>= 3` (`12+` recommended) diverse poses before `Save`.
- [ ] Calibrated `parent_t_camera` persisted to `.updates.pbtxt` on disk and cross-checked with a gentle `5 N` F/T touch-off.
