# Intrinsic Core — Visuoforce Robotics Plugin

<p align="center">
  <img src="assets/logo.png" alt="Intrinsic Core Visuoforce Plugin" width="140" />
</p>

Build, simulate, and deploy industrial robotics solutions on [Intrinsic Core™](https://github.com/intrinsic-ai/intrinsic-core) that combine **3D vision perception** with **real-time 6-axis force-torque (F/T) control**.

This Antigravity plugin equips agents with Intrinsic Core architectural guardrails, physical robot and contact-force safety rules, zero-dependency Python helpers, and progressive-disclosure skills spanning perception, camera-to-robot calibration, ICON real-time admittance control, Solution Building Library (SBL) Behavior Trees, custom skill/service authoring, and Gazebo-to-hardware transfer.

## Installation

Clone into your global Antigravity plugins directory (discovered automatically on the next turn):

```bash
git clone https://github.com/mirkow/intrinsic-core-antigravity-plugin.git ~/.gemini/config/plugins/intrinsic-core
```

Or on Windows (PowerShell):

```powershell
git clone https://github.com/mirkow/intrinsic-core-antigravity-plugin.git "$HOME\.gemini\config\plugins\intrinsic-core"
```

## End-to-End Visuoforce Pipeline

```mermaid
flowchart LR
    Z["0. Build Digital Twin\nWrist RGB/RGB-D or Cell Photos\n(SceneObject SDF + .updates.pbtxt)"] --> A["1. Calibrate\nCamera-to-Robot\n(< 1 px / < 1 mm)"]
    A --> B["2. Perceive 6D Pose\nSAM 3 + FoundationPose\n(CameraService / SBL)"]
    B --> C["3. Synthesize Frames\nroot_t_target + Standoff\n(ObjectWorld)"]
    C --> D["4. Plan Free-Space Move\nCollision-Checked Approach\n(move_robot / ComputeIk)"]
    D --> E["5. Tare & Compliant Contact\nICON F/T Admittance\n(MakeContact / ApplyForce)"]
    E --> F["6. Settle, Actuate & Verify\nAttach/Clamp + Linear Retract\n(Post-Settle Measurement)"]
```

## Included Customizations

### Conditional Rules (`rules/`)
Loaded via `model_decision` only when working on Intrinsic Core, ICON, SBL, force-torque, or perception robotics tasks:

- **[`intrinsic_force_safety.md`](rules/intrinsic_force_safety.md)**: Simulation-first gate (`--operation_mode=sim` before `real`), unloaded settled F/T taring (`num_taring_cycles: 100`), deadband margin (`> 2x` projected deadband norm), collision-checked standoff before low-level ICON control, payload mutation outside sessions, and safe fault clearing.
- **[`intrinsic_architecture_standards.md`](rules/intrinsic_architecture_standards.md)**: Stateless `skill_interface.Skill` design, persistent `intrinsic_service` offloading, hermetic Bazel 8+ Bzlmod (`@ai_intrinsic_sdks`), Protobuf contracts, Envoy `x-resource-instance-name` routing, and strict SI meter / quaternion / `Matrix6d` / `CartesianLimits` invariants.

### Skills (`skills/`)

| Skill | Focus | Helper Script & Reference |
| :--- | :--- | :--- |
| **[`intrinsic-digital-twin`](skills/intrinsic-digital-twin/SKILL.md)** | Lean 4-step workcell digital twin builder from wrist-mounted RGB-D/RGB cameras (with optional on-cluster SAM 3 masks) or user cell photos -> audited meter-scale `SceneObject` SDF + `.stl` meshes + `ObjectWorldUpdates` `.updates.pbtxt` + interactive 3D HTML preview. | [`digital_twin_builder.py`](skills/intrinsic-digital-twin/scripts/digital_twin_builder.py), [`reconstruction_and_scene_objects.md`](skills/intrinsic-digital-twin/references/reconstruction_and_scene_objects.md) |
| **[`intrinsic-ft-control`](skills/intrinsic-ft-control/SKILL.md)** | `HalForceTorqueSensorPartConfig`, `ForceControlSettings`, F/T taring, ICON `MakeContact` / `ApplyForce` / `AlignRotationWithFrame` / `Push` / `CartesianAdmittanceAction`, damping & directional stiffness tuning. | [`ft_tuning_calculator.py`](skills/intrinsic-ft-control/scripts/ft_tuning_calculator.py), [`icon_force_actions_and_state_vars.md`](skills/intrinsic-ft-control/references/icon_force_actions_and_state_vars.md) |
| **[`intrinsic-perception-pose`](skills/intrinsic-perception-pose/SKILL.md)** | `CameraService`, `nvidia_pose_estimator` (SAM 3 + FoundationStereo + FoundationPose), one-shot model registration, `capture_images`, `estimate_pose_multi_view`, in-hand refinement, and KVStore cleanup. | [`dynamic_contact_frames.py`](skills/intrinsic-perception-pose/scripts/dynamic_contact_frames.py), [`nvidia_pose_estimator_and_cameras.md`](skills/intrinsic-perception-pose/references/nvidia_pose_estimator_and_cameras.md) |
| **[`intrinsic-camera-calibration`](skills/intrinsic-camera-calibration/SKILL.md)** | 5-stage `CalibrationService` and 5 BT calibration skills (`STATIONARY_CAMERA` & `MOVING_CAMERA`), meter-unit `CharucoPattern`, `< 1 px` / `< 1 mm` gating, `pbtxt` persistence, and F/T datum touch-off verification. | [`calibration_and_pbtxt_persistence.md`](skills/intrinsic-camera-calibration/references/calibration_and_pbtxt_persistence.md) |
| **[`intrinsic-visuoforce-bt`](skills/intrinsic-visuoforce-bt/SKILL.md)** | Composing SBL (`intrinsic.solutions`) Behavior Trees fusing 6-DoF vision, `move_robot` constraints, resilient `move_to_contact` (`bt.Retry` unloaded re-tare + `bt.Fallback`), contact-pair collision exclusions, and linear retract. | [`visuoforce_bt_patterns.py`](skills/intrinsic-visuoforce-bt/scripts/visuoforce_bt_patterns.py), [`sbl_bt_motion_and_cel.md`](skills/intrinsic-visuoforce-bt/references/sbl_bt_motion_and_cel.md) |
| **[`intrinsic-skill-service-authoring`](skills/intrinsic-skill-service-authoring/SKILL.md)** | Authoring stateless custom F/T + perception `skill_interface.Skill` leaf nodes and containerized `intrinsic_service` gRPC backends with hermetic Bazel Bzlmod and `py_test`. | [`bazel_sdk_targets_and_protos.md`](skills/intrinsic-skill-service-authoring/references/bazel_sdk_targets_and_protos.md) |
| **[`intrinsic-sim2real-diagnostics`](skills/intrinsic-sim2real-diagnostics/SKILL.md)** | Sim-to-real transfer (`Gazebo` -> `UR` / `KUKA` / `FANUC`), `inctl` cluster and ICON operations, preflight health auditing, Gazebo contact-settling vs physical F/T diagnostics, and PCIe/GPU checks. | [`preflight_workcell_check.py`](skills/intrinsic-sim2real-diagnostics/scripts/preflight_workcell_check.py), [`diagnostic_decision_trees.md`](skills/intrinsic-sim2real-diagnostics/references/diagnostic_decision_trees.md) |

## Example Prompts

- *"Build an Intrinsic Core digital twin of our UR5e cell from these 3 workbench photos (1.2 m × 0.8 m table, robot base 20 cm from the rear edge) with conservative collision padding, audit it, and export `SceneObject` SDFs and `digital_twin.updates.pbtxt`."*
- *"Plan a 6-pose wrist RGB-D scan around our fixture table, back-project the SAM 3 mask depth samples for the vise and parts bin, and generate the meter-scale Intrinsic Core digital twin for Gazebo."*
- *"Build an Intrinsic Core Behavior Tree that moves to a view pose, estimates a bracket's 6D pose with FoundationPose, computes dynamic pre-contact and seating frames, and seats the bracket into a fixture with an 8 N compliant touchdown."*
- *"Calculate Surdilovic overdamped damping, directional nullspace stiffness, and minimum valid contact force for a UR5e with 1.5 N deadband and 60,000 N/m contact stiffness, and generate the `HalForceTorqueSensorPartConfig`."*
- *"Scaffold a custom stateless ICON skill in Bazel that tares the wrist F/T sensor, approaches along tool +Z until 6 N contact, aligns tool rotation flat against the surface (`AlignRotationWithFrame`), and stops cleanly on cancellation."*
- *"Diagnose why `move_to_contact` fails with error `10301` (`Stabilize action timed out`) in Gazebo simulation and add a safe unloaded standoff re-tare retry."*

## Safety on Physical Robots

> [!WARNING]
> Force-controlled and vision-guided industrial manipulators can injure personnel and damage tooling or fixtures if misconfigured. Always test in Gazebo simulation (`--operation_mode=sim`) first, verify camera-to-robot extrinsics and F/T deadband/threshold settings before contact, keep E-stops within immediate reach, and require explicit operator confirmation before running with `--operation_mode=real`.

## References

- [Intrinsic Core GitHub Repository](https://github.com/intrinsic-ai/intrinsic-core)
- [Open Machine Tending Solution (`intrinsic-omts`)](https://github.com/intrinsic-ai/intrinsic-omts)
- [Intrinsic Developer Portal](https://developer.intrinsic.ai)

## License

Licensed under the [Apache License 2.0](LICENSE).
