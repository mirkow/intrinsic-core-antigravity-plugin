---
name: intrinsic-sim2real-diagnostics
description: >-
  Deploys, audits, and debugs Intrinsic Core force-torque and perception
  solutions across Gazebo simulation (--operation_mode=sim) and physical robot
  workcells (--operation_mode=real, UR e-Series, KUKA RSI, FANUC) using inctl
  and preflight_workcell_check.py. Use whenever diagnosing move_to_contact
  timeouts (10301/10302), ICON faults, two-tier hardware propagation, Gazebo vs
  physical F/T discrepancies, slow CAD collision planning, Zenoh KVStore OOMs,
  or PCIe GPU-vs-RT-NIC contention. Don't use for non-Intrinsic platforms.
---

# Intrinsic Core Sim-to-Real Transfer & Visuoforce Diagnostics

Run [`preflight_workcell_check.py`](scripts/preflight_workcell_check.py) before executing robot Behavior Trees or transitioning from `--operation_mode=sim` to `--operation_mode=real`, and consult [`references/diagnostic_decision_trees.md`](references/diagnostic_decision_trees.md) whenever an error or timeout trips.

## 1. Staged Sim-to-Real Promotion Protocol

1. **Preflight Audit (`preflight_workcell_check.py`)**:
   ```bash
   python skills/intrinsic-sim2real-diagnostics/scripts/preflight_workcell_check.py --address localhost:17080
   ```
   Verifies gateway reachability, `inctl service state list` (`STATE_CODE_ENABLED`), `inctl icon status --instance_name=icon` (`Operational Status: ENABLED`, `requested_behavior == REQUESTED_BEHAVIOR_NORMAL_OPERATION`), and installed F/T + perception skills.
2. **Stage 1 — Hermetic Unit Tests & Kinematic Preview**:
   - Run `bazel test //tests/...` (avoid bare `bazel test //...` without `--build_tests_only`).
   - Optionally dry-run SBL kinematic logic in `fast_preview` mode before stepping Gazebo.
3. **Stage 2 — Gazebo Physics & Simulated Camera + F/T (`--operation_mode=sim`)**:
   - Stop any prior deployment (`inctl solution stop --address=localhost:17080`), deploy with `--operation_mode=sim`, install perception model `DataAssets`, recreate `nvidia_pose_estimator_service`, and run SBL in `reality` mode (default).
   - **Known Gazebo vs. Real F/T Difference (`Error 10301: Stabilize action timed out`)**: Rigid-body contact solver jitter in Gazebo can prevent `IS_SETTLED` from firing within `SETTLING_TIMEOUT_S = 2.0 s` or drop `sensed_force_magnitude` below `min_contact_force` after `JOINT_STOP`. Wrap `move_to_contact` in `bt.Retry` with a linear recovery back to the unloaded standoff ([`intrinsic-visuoforce-bt`](../intrinsic-visuoforce-bt/SKILL.md)).
4. **Stage 3 — Physical Workcell Commissioning (`--operation_mode=real`, Explicit User Consent Required)**:
   - Confirm `PREEMPT_RT` kernel, dedicated RT Ethernet NIC (`500 Hz` UR / `250 Hz` KUKA RSI / `1 kHz`), physical E-stop reachability, and calibrated camera-to-robot extrinsics (`< 1.0 px`, `< 1.0 mm`, persisted to `.updates.pbtxt`).
   - Disable any simulation-only linear seat fallbacks (`enable_sim_linear_fallback=False`).
   - Verify **PCIe Root Complex Isolation**: On IPCs where a discrete NVIDIA GPU shares a PCIe root complex with the real-time robot NIC, heavy TensorRT DMA during `nvidia_pose_estimator` inference can stall RT NIC interrupts (`inctl icon status` disconnects). Sequence camera inference **while the robot is stationary** at `view` before starting ICON force-control sessions, and inspect `nvidia-smi -a` / `lshw -class network -businfo`.
5. **Post-Settle Physical Completion Verification**:
   - Judge task success from measurements taken **after** release/clamp and physical settling (`wrench_at_tip`, gripper finger width / clamp DIO status, or post-place verification image)—never from commanded waypoints alone.

## 2. Anti-Thrashing Circuit Breakers (Cap Retries at `<= 2`)

- **Motion Planning / IK Stalls (`> 5 s`)**: Stop retrying after 2 failures. Check `world` logs for `Large volume mesh detected` (millimeter-scaled CAD mesh inflated `1e9x` -> scale by `0.001` to meters) and inspect `ComputeIkResult.ik_debug_information.ik_solutions`.
- **ICON `FAULTED` or `AlreadyExistsError`**: Stop after 2 attempts. Check `safety_status.requested_behavior`; remove stale `/tmp/intrinsic_icon/*.lock` only if a container crashed, then run `inctl icon clear-faults --instance_name=icon --address=localhost:17080` (and `inctl service state restart <ft_device_service>` if an independent EtherCAT F/T `DeviceService` faulted).
- **UR Protective-Stop Tare Log**: On `ur_module`, `Failed to tare within the specified number of cycles` immediately following protective-stop recovery is a known benign single-cycle status artifact; verify `wrench_at_tip` near zero rather than aborting.

## Verification Checklist

- [ ] `preflight_workcell_check.py` reports gateway healthy, services `ENABLED`, and ICON `ENABLED` + `NORMAL_OPERATION`.
- [ ] Mode switches preceded by `inctl solution stop --address=localhost:17080`.
- [ ] `--operation_mode=real` gated on explicit user approval with `enable_sim_linear_fallback=False`.
- [ ] Completion verified from post-settle sensor/world measurements rather than commanded setpoints.
