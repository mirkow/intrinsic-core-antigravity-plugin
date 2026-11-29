---
name: intrinsic-ft-control
description: >-
  Configures and programs 6-axis force-torque sensors and real-time compliant
  force/admittance control on Intrinsic Core (ICON): HalForceTorqueSensorPart,
  ForceControlSettings, wrench taring, MakeContact, ApplyForce,
  AlignRotationWithFrame, Push anti-jamming oscillations,
  CartesianAdmittanceAction, Surdilovic overdamping, directional stiffness, and
  IconSkillCanceller. Use whenever configuring F/T hardware parts, tuning
  contact forces/stiffness/deadbands, or writing force-controlled robot skills
  and scripts on Intrinsic Core. Don't use for non-Intrinsic simulators or pure
  vision tasks without contact control.
---

# Intrinsic Core Force-Torque Sensor & ICON Admittance Control

Compose this skill with [`intrinsic_force_safety.md`](../../rules/intrinsic_force_safety.md) and [`ft_tuning_calculator.py`](scripts/ft_tuning_calculator.py). For full action schemas, state variable constants, and wrench frame definitions, read [`references/icon_force_actions_and_state_vars.md`](references/icon_force_actions_and_state_vars.md).

## 1. Configure `HalForceTorqueSensorPart` in `IconMainConfig`

Expose the wrist 6-axis F/T sensor (`force_torque_status` + `force_torque_command`) alongside `HalArmPart` in your `icon_config.textproto` so the robot's `ResourceHandle` populates both `Icon2PositionPart` and `Icon2ForceTorqueSensorPart`:

- **Kinematic frames**: Set `target_link_name` (e.g., `"wrist_3_link"`) and `ft_sensor_link_name` (e.g., `"InternalForceTorqueSensor"`) matching the robot SDF/Xacro so ICON transforms wrenches into `wrench_at_tip`.
- **`ForceControlSettings` tuning invariants**:
  - `sensed_wrench_deadband`: Per-axis noise truncation (`x, y, z` in N, `rx, ry, rz` in N·m; typically `0.5–1.5 N` and `0.05–0.2 N·m` on UR e-Series).
  - `excessive_force_threshold` / `excessive_torque_threshold`: Hard ceiling triggering a protective stop (`50–85 N`, `8.5–50 N·m`).
  - `virtual_translational_inertia` (kg) & `virtual_rotational_inertia` (kg·m²): **Must exceed** physical EOAT + workpiece mass/inertia (`7–15 kg`, `1–7 kg·m²`). Higher virtual inertia slows contact acceleration and improves passivity against stiff fixtures.
  - Optional `spectral_stability_monitor_settings`: Monitors high-frequency wrench oscillation above `crossover_frequency` (default `4 Hz`, valid `[1.0, 0.5 * f_c]`).

Validate thresholds, Surdilovic overdamping $D$, expected free-space approach speed $v_{\text{approach}} = D_{\text{trans}}^{-1} F_{\text{ref}}$, and generate a ready-to-paste `parts_by_name` block using [`ft_tuning_calculator.py`](scripts/ft_tuning_calculator.py):

```bash
python skills/intrinsic-ft-control/scripts/ft_tuning_calculator.py \
  --contact-force 8.0 --direction 0 0 1 \
  --deadband-force 0.5 0.5 0.5 --max-force 50.0 \
  --virtual-mass 7.0 --virtual-rot-inertia 7.0 \
  --contact-stiffness 60000 --emit-textproto
```

## 2. Choose the Right Force Control Layer

1. **Built-in SBL `ai.intrinsic.move_to_contact` Skill** (`@intrinsic-core//intrinsic/manipulation/skills/force:move_to_contact_skill`):
   - Best for guarded surface probing, part height localization, vise seating, and gentle placement inside Behavior Trees (see [`intrinsic-visuoforce-bt`](../intrinsic-visuoforce-bt/SKILL.md)).
   - Accepts `tool` (`TransformNodeReference` descendant of the wrist F/T sensor), `fixed_vector` (or `target` direction frame), `contact_force` (N), `timeout_sec`, optional `tool_translational_stiffness_in_nullspace` (`200–500 N/m` typical, or `no_translational_compliance`), `tool_rotational_stiffness_in_nullspace` (`N·m/rad`), and `default_contact_stiffness` (`CONTACT_STIFFNESS_LOW` = `5,000`, `MEDIUM` = `60,000`, `HIGH` = `100,000 N/m`) or explicit `mechanical_stiffness_at_contact`.
2. **ICON Python Client API Force Primitives (`"intrinsic.force_primitive"`)**:
   - Use inside custom stateless skills (`skill_interface.Skill`) when chaining multi-stage real-time contact transitions at `500 Hz–1 kHz`:
     - `MakeContact`: Zero stiffness along `motion_direction` with feedforward force `max_contact_force` + orthogonal nullspace springs.
     - `ApplyForce`: Up to 3 directional forces (`DirectionAndForce`; set `force: 0` for pure zero-force compliance along an axis!) and up to 3 torques (`AxisAndTorque`), e.g., compliant insertion while maintaining downward seating pressure.
     - `AlignRotationWithFrame`: Compliant rotational alignment (`rotational_stiffness_rx/ry/rz`, default `100 N·m/rad`) to seat flat against a tilted/chamfered datum with optional push `DirectionAndForce`.
     - `Hold`: Compliant pose hold accepting real-time streaming setpoints.
3. **Full 6-DoF `"intrinsic.cartesian_admittance_action"`** (`cartesian_admittance_utils.create_cartesian_admittance_action`):
   - Use when specifying full `(6, 6)` `virtual_cartesian_inertia`, `cartesian_stiffness`, `cartesian_damping` (row-major `Matrix6d`), `wrench_selection_matrix` (orthogonal projection), `task_t_tool_reference_pose`, `tool_reference_twist`, `tool_reference_wrench`, `NullspaceTarget`, or `pose_error_integrator_gain`.

## 3. Canonical 4-Stage Real-Time Contact State Machine

Always precede ICON force actions with a collision-checked `move_robot` move to a free-space standoff (`1–5 cm`), confirm `"intrinsic.is_settled"`, and wire the real-time state machine inside `with icon_client.start_session([pos_part, ft_part], ...) as session:`:

```text
[0: TARE (free space)] --is_done()--> [1: APPROACH (LPF on)]
  --(elapsed > 0.05s AND sensed_force > stop_switching_force)--> [2: STABILIZE (LPF disabled)]
  --(sensed_force > stop_switching_force AND is_settled) OR (elapsed > 2.0s)--> [3: JOINT_STOP]
  --stop.is_settled--> DONE
```

Critical implementation rules (see [`references/icon_force_actions_and_state_vars.md`](references/icon_force_actions_and_state_vars.md) for code):
- **Deadband check**: Enforce `contact_force > 2.0 * projected_wrench_deadband_norm` and `stop_switching_force = max(0.5 * contact_force, 2.0 * projected_wrench_deadband_norm)`.
- **Inertial spike guard**: Gate the `APPROACH -> STABILIZE` reaction with `Condition.is_greater_than(StateVariables.ELAPSED_TIME_SECONDS, 0.05)` so initial tool acceleration inertia never false-triggers contact.
- **Seamless wrench handoff**: Set `disable_reference_lowpass_filter=False` on the first force primitive (`APPROACH`) and `disable_reference_lowpass_filter=True` (or `lowpass_filter_constant=1.0` in `CartesianAdmittanceAction`) on chained follow-up force primitives (`STABILIZE`) so reference force does not ramp back from zero mid-contact.
- **Cooperative cancellation & post-stop verification**: Run via `cancelation.IconSkillCanceller(session, context.canceller, tare_action, stop_action, success_condition=Condition.is_true(stop_utils.StateVariables.IS_SETTLED))`, then read `icon_client.get_status().part_status[ft_part_name].wrench_at_tip` to confirm residual contact force exceeds deadband.

## Verification Checklist

- [ ] `2.0 * projected_deadband < contact_force <= excessive_force_threshold` verified with `ft_tuning_calculator.py`.
- [ ] `virtual_translational_inertia` > physical EOAT + workpiece mass; approach speed `||D^-1 F|| <= max_translational_velocity`.
- [ ] Arm settled in unloaded free space (`is_settled`) before `TareForceTorqueSensor` (`num_taring_cycles >= 100` for custom actions).
- [ ] `ELAPSED_TIME_SECONDS > 0.05` spike guard and `disable_reference_lowpass_filter=True` on chained force stages.
- [ ] Session wrapped in `with icon_client.start_session(...)` + `IconSkillCanceller`, checking `wrench_at_tip` after settle.
