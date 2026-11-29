# Visuoforce Symptom-to-Fix Diagnostic Decision Trees

## 1. Force-Torque & ICON Control Diagnostics

| Symptom / Error Code | Root Cause | Targeted Remediation |
| :--- | :--- | :--- |
| `SkillError 10201: Parameter contact_force must be greater than 2 * norm of sensed_wrench_deadband` | `contact_force <= 2 * projected_wrench_deadband_norm` | Raise `contact_force` or lower `sensed_wrench_deadband` in `HalForceTorqueSensorPartConfig` (verify with `ft_tuning_calculator.py`). |
| `SkillError 10301: Stabilize action timed out without making contact` | Early inertial transient triggered `STABILIZE` mid-air, OR Gazebo rigid contact bounced below `min_contact_force` | Ensure `MIN_APPROACH_TIME_S = 0.05` s guard, start from closer standoff (`1–3 cm`), wrap in `bt.Retry` returning linearly to unloaded standoff before re-taring, or tune `mechanical_stiffness_at_contact`. |
| `SkillError 10302: Approach action timed out without making contact` | Standoff too far for `v_approach = D^-1 F_ref` within `timeout_sec`, or vision Z underestimated depth | Increase `timeout_sec`, move standoff closer (`2–3 cm`), or lower `contact_stiffness` (`LOW`/`MEDIUM`) if surface permits. |
| `ValueError: The defined force can result in a velocity of X m/s, but max_translational_velocity is Y m/s` | High `contact_force` + low damping produces excessive free-space speed | Lower `contact_force`, increase `virtual_translational_inertia`, or raise `mechanical_stiffness_at_contact`. |
| Contact bounce / chatter / oscillation against stiff metal fixture | `virtual_translational_inertia` too small or `contact_stiffness` set too low for rigid environment | Increase `virtual_translational_inertia` (`10–15 kg`) and set `CONTACT_STIFFNESS_HIGH` (`100,000 N/m`); ensure `disable_reference_lowpass_filter=True` on `STABILIZE`. |
| `inctl icon ...` returns `rpc error: code = Unimplemented` | Missing Envoy routing header `x-resource-instance-name` | Always pass `--instance_name=icon` on `inctl icon` commands. |
| `OpenSession` blocks with `Delaying start of session because of a safety action` | Prior fault/stop action still finishing on requested part | Inspect `inctl icon status --instance_name=icon`, verify `requested_behavior == NORMAL_OPERATION`, and clear faults via `inctl icon clear-faults --instance_name=icon`. |
| `FAILED_PRECONDITION` on `icon_client.set_payload(...)` | Called while an active `OpenSession` holds the `"arm"` part | Close the ICON session first, call `set_payload(...)` while stationary, then open the next session. |

---

## 2. Perception, World & Motion Planning Diagnostics

| Symptom / Error Code | Root Cause | Targeted Remediation |
| :--- | :--- | :--- |
| `move_robot` stalls for minutes; `world` logs `Large volume mesh detected` | Workpiece or fixture CAD imported in millimeters (`1e9x` volume) | Rescale mesh by `0.001` to meters or attach simplified convex collision geometry; call `ClearCache` when idle. |
| Retreat after contact fails at `Segment 0: Invalid initial joint configuration... collision(s) detected` | Sensed joint noise at contact places TCP `0.1–0.5 mm` inside part collision hull | Pass scoped `CollisionSettings` excluding `(tool, workpiece)` / `(workpiece, fixture)` on the initial linear retreat segment. |
| Linear approach fails with `maximum_absolute_joint_configuration_error` near `6.283 rad` | $2\pi$ wrist flip across joint limit from preceding `ANY` branch | Enable `ensure_same_branch=True` / `prefer_same_branch=True` and select closest symmetry quaternion (`dynamic_contact_frames.py`). |
| `RunPoseEstimation` fails with `INVALID_ARGUMENT` | Missing RGB or meter `PIXEL_DEPTH` in `CaptureResult`, or `capture_data_list` length `!= 1` | Configure `sensor_ids` to capture exactly 1 intensity + 1 depth stream (e.g., `[1, 4]` on Orbbec). |
| `nvidia_pose_estimator_service` takes 60+ seconds on repeated calls | Short-lived client left `cleanup_model_on_destruction = true` | Set `cleanup_model_on_destruction = false` so TensorRT engines stay resident on GPU. |
| `zenoh-router` restarts; skills fail with `Frame [root] does not exist` | Orphaned `capture_results/<UUID>` buffers filled Zenoh KVStore RAM | Evict consumed KVStore keys inside `try...finally` blocks. |
| `no healthy upstream` when deploying solution without flags | `default_operation_mode = "real"` booted ICON without RT kernel / physical robot | Stop solution (`inctl solution stop --address=localhost:17080`) and redeploy with `-- --address=localhost:17080 --operation_mode=sim`. |
