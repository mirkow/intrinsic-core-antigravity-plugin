---
name: intrinsic-force-safety
trigger: model_decision
description: >-
  Mandatory physical robot, real-time ICON session, and force-torque sensor
  safety rules for Intrinsic Core applications. Use whenever configuring,
  commanding, scripting, calibrating, or debugging robot motion, ICON real-time
  actions, force-torque sensors, admittance/impedance controllers, or workcell
  deployments on Intrinsic Core. Don't use for non-robotics tasks or unrelated
  simulators that do not use Intrinsic Core.
---

# Intrinsic Core Robot & Force-Torque Safety Rules

When authoring, configuring, or executing robot motion and force-torque (F/T) control on Intrinsic Core:

1. **Simulation-First Verification & Explicit Real-Hardware Consent**
   - Develop and verify Behavior Trees, custom skills, and ICON action graphs against Gazebo simulation (`--operation_mode=sim`) before targeting physical hardware.
   - **Never deploy or execute physical motion (`--operation_mode=real`) without explicit user confirmation.** Note that many `intrinsic_solution` targets set `default_operation_mode = "real"`—always pass `--operation_mode=sim` explicitly unless real execution was confirmed.
   - Stop active solutions (`inctl solution stop --address=localhost:17080`) and confirm running services have terminated before switching a cluster between `sim` and `real`.

2. **Unloaded Settled F/T Taring & Force Threshold Invariants**
   - **Settle in free space before taring**: Never run `"intrinsic.tare_force_torque_sensor"` while the manipulator is moving, vibrating, or in contact with a surface/fixture. Always wait for `IsTrue("intrinsic.is_settled")` on the preceding motion action at an unloaded standoff pose (with `num_taring_cycles: 100` in custom admittance flows; `0` is invalid).
   - **Retry from unloaded standoff**: If a compliant contact attempt (`move_to_contact` or custom `MakeContact`) fails or times out, retract linearly back to the unloaded standoff pose in the retry recovery branch **before** re-running `ActionId.TARE`—re-taring while pressed against a part zeroes out live contact force and risks crushing hardware on the next push.
   - **Deadband & ceiling bounds**: Enforce `2.0 * projected_wrench_deadband_norm < contact_force <= excessive_force_threshold` (where `projected_wrench_deadband_norm = ||diag(sensed_wrench_deadband.force) @ d_hat||`). A target force below `2x` deadband is masked and will push indefinitely until timeout or hardware limit.
   - **Virtual inertia stability bound**: Configure `ForceControlSettings.virtual_translational_inertia` and `virtual_rotational_inertia` strictly **greater than** the physical tool + workpiece payload mass/inertia, and inspect `wrench_at_tip` (compensated) rather than `wrench_at_ft_uncompensated` for contact logic.

3. **Collision-Checked Standoff Before Low-Level ICON Control**
   - Low-level ICON Client API actions (`intrinsic.force_primitive`, `intrinsic.cartesian_admittance_action`, `intrinsic.point_to_point_move`, `intrinsic.trajectory_tracking`) enforce joint/Cartesian limits **without scene obstacle collision checking**. Always use a collision-checked planner (`ai.intrinsic.move_robot` or `MotionPlannerClient`) to reach a close pre-contact standoff (`1–5 cm` from contact) before engaging low-level ICON force control.
   - Precede `create_trajectory_tracking_action` with a point-to-point move so initial joint deviation from `waypoints[0]` is `< 0.1 rad`.
   - Wrap every ICON session in `with icon_client.start_session(...) as session:` and wire cooperative cancellation via `IconSkillCanceller(..., stop_action, success_condition=Condition.is_true(stop_utils.StateVariables.IS_SETTLED))` so aborts decelerate smoothly to zero velocity.
   - Update robot payloads (`icon_client.set_payload(...)` or `change_payload_index`) **strictly outside** active ICON sessions while the arm is stationary.

4. **Safety Status Dominance & Non-Destructive Fault Recovery**
   - Before opening an ICON control session, verify `Operational Status: ENABLED` and `safety_status.requested_behavior == REQUESTED_BEHAVIOR_NORMAL_OPERATION` (`inctl icon status --instance_name=icon --address=localhost:17080`). Never check `estop_button_status` alone, as light curtains and door interlocks assert `SAFE_STOP_1/2` while E-stop reports disengaged.
   - Clear software faults via `inctl icon clear-faults --instance_name=icon --address=localhost:17080` after resolving physical safety stops. **Never** kill or restart hardware module pods (`rs-ur-module`, etc.) while `rs-robot-controller` is running, which corrupts shared-memory futexes and deadlocks the real-time loop.
   - Use zero-part monitoring sessions (`parts = []`) with freestanding reactions (`@{part}.ADIOPart.di.{block}[{idx}]`) for passive I/O waits rather than locking the `"adio"` part slot.
