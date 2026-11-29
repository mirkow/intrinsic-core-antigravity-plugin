# ICON Force-Torque Actions, Wrenches & State Variables Reference

## 1. Three Sensed Wrench Representations in `PartStatus`

When reading `icon_client.get_status().part_status[ft_part_name]`:

| Field | Frame | Compensation | When to Use |
| :--- | :--- | :--- | :--- |
| `wrench_at_ft_uncompensated` | Sensor (`ft_sensor_link_name`) | Raw (unfiltered, untared, includes tool gravity) | Sensor hardware bring-up and raw saturation checks only. |
| `wrench_at_ft` | Sensor (`ft_sensor_link_name`) | Low-pass filtered, tared, payload/gravity compensated | Debugging sensor-local bias and cable tug. |
| `wrench_at_tip` | Robot Tip (`target_link_name`) | Low-pass filtered, tared, compensated, transformed to tip | **All contact detection, insertion, and post-stop verification.** |

---

## 2. Built-in ICON Action Signatures for Force-Controlled Workflows

| Action Signature | Python Builder (`intrinsic.icon.actions.*` / `create_action_utils`) | Slot Map | Key Parameters & Behavior |
| :--- | :--- | :--- | :--- |
| `"intrinsic.tare_force_torque_sensor"` | `tare_force_torque_sensor_utils.create_tare_force_torque_sensor_action` | `"ft_sensor"` (single string) | `num_taring_cycles` (`> 0`; use `100` in custom admittance skills to cut noise $\sigma / \sqrt{N}$). Transitions on `Condition.is_done()`. |
| `"intrinsic.force_primitive"` | `force_primitive_utils.create_make_contact_action` (or `actions.Action` with `ForcePrimitiveFixedParams`) | `{"arm": pos_part, "ft_sensor": ft_part}` | Runs `MakeContact`, `ApplyForce`, `AlignRotationWithFrame`, or `Hold` with `TaskParams` (`robot_tip_t_robot_tool`, `robot_base_t_task`, `environment_stiffness`) and `disable_reference_lowpass_filter`. |
| `"intrinsic.cartesian_admittance_action"` | `cartesian_admittance_utils.create_cartesian_admittance_action` / `create_approach_contact_action` / `create_stabilize_contact_action` | `{"arm": pos_part, "ft_sensor": ft_part}` | Full 6x6 `CartesianImpedanceParameters`: `virtual_cartesian_inertia`, `cartesian_stiffness`, optional `cartesian_damping` (defaults to critical damping), `wrench_selection_matrix`, `NullspaceTarget`, `AlgorithmConfiguration` (`jacobian_pinv_damping` in `[0, ~0.01]`, `pose_error_integrator_gain >= 0`), and `lowpass_filter_constant` in `(0.0, 1.0]`. |
| `"intrinsic.stop"` | `stop_utils.create_stop_action` | `"arm"` (single string) | Decelerates all joints smoothly to zero velocity. Wait on `stop_utils.StateVariables.IS_SETTLED` (`"is_settled"`). |
| `"intrinsic.point_to_point_move"` | `point_to_point_move_utils.create_point_to_point_move_action` | `"arm"` | Jerk-limited joint move; exposes `"intrinsic.is_settled"`. |
| `"intrinsic.trajectory_tracking"` | `trajectory_tracking_action_utils.create_trajectory_tracking_action` | `"arm"` | Tracks `plan_response.trajectory.discretized` (`JointTrajectoryPVA`). Current joints must be within `< 0.1 rad` of `waypoints[0]`. |

---

## 3. Force Primitives Schema (`intrinsic_proto.force`)

Defined in `intrinsic/icon/control/primitives/force_control/proto/force_primitives.proto`:

- **`MakeContact`**:
  - `motion_direction` (`Direction`: `axis` enum `X/Y/Z/MINUS_X/MINUS_Y/MINUS_Z` or `Vector3` in `robot_base_t_task` frame).
  - `max_contact_force` (`double`, N): Feedforward wrench magnitude along `motion_direction` (with `0 N/m` stiffness along that axis).
  - `controller_params`: `translational_stiffness_orthogonal_to_direction` (`200–500 N/m` typical, or `no_translational_compliance`) and `rotational_stiffness_orthogonal_to_direction` (`N·m/rad`, or `no_rotational_compliance`).
- **`ApplyForce`**:
  - `repeated DirectionAndForce forces` (up to 3 orthogonal axes; set `force: 0.0` to make an axis freely compliant during passive alignment!).
  - `repeated AxisAndTorque torques` (up to 3 axes, N·m).
- **`AlignRotationWithFrame`**:
  - `reference_frame` (`TransformNodeReference`, `task_frame_t_reference_frame`, or `task_frame`).
  - `optional DirectionAndForce force`: Simultaneous seating push while aligning rotation (`rotational_stiffness_rx/ry/rz` default `100 N·m/rad`).
- **`Push` (Anti-Jamming Peg/Slot Insertion Pattern)**:
  - Combines `motion_direction` + `push_force` with optional `RotationalOscillationParams` (`frequency` default `1 Hz`, `amplitude` default `0.17 rad` ~ `10 deg`) and `TranslationalOscillationParams` (`amplitude` default `0.0005 m`, `motion_velocity` default `0.01 m/s`) plus low orthogonal stiffness (`10 N/m`, `2 N·m/rad`) to break static friction and prevent wedging/jamming.

---

## 4. Real-Time State Variables & `StateVariablePath` Expressions

### Action-Local State Variables (`cartesian_admittance_utils.StateVariables`)
Used on `"intrinsic.force_primitive"` and `"intrinsic.cartesian_admittance_action"`:
- `StateVariables.SENSED_FORCE` (`"intrinsic.sensed_force"`): $\|F\|_2$ in N at tool frame.
- `StateVariables.IS_SETTLED` (`"intrinsic.is_settled"`): `True` when velocity errors are below threshold and force remains within `force_settled_band` (default `3 N`).
- `StateVariables.SETTLED_FOR_SECONDS` (`"intrinsic.settled_for_seconds"`): Continuous duration settled.
- `StateVariables.ELAPSED_TIME_SECONDS` (`"elapsed_time_seconds"`): Seconds since action started.
- `StateVariables.DISTANCE_TRAVELED` (`"intrinsic.translational_distance_traveled"`): Meters traveled along `translational_distance_along` (defined in initial target frame).
- `StateVariables.MAX_DISPLACEMENT_IN_WINDOW` (`"maximum_translational_displacement_in_time_window"`).

> **Watch out for `"is_settled"` naming differences**: `stop_utils.StateVariables.IS_SETTLED` is `"is_settled"`, whereas motion/admittance actions use `"intrinsic.is_settled"`. Always import each module's `StateVariables` constants rather than hardcoding strings.

### Part-Level Freestanding Paths (`icon_api.StateVariablePath`)
Evaluate directional wrenches or arm speed directly on any control cycle:
```python
from intrinsic.icon.python import icon_api

fz_tip = icon_api.StateVariablePath.ForceTorque.wrench_at_tip(
    ft_part_name, icon_api.StateVariablePath.ForceTorque.WrenchDimension.Z
)
f_norm = icon_api.StateVariablePath.ForceTorque.force_magnitude_at_tip(ft_part_name)
tip_vel = icon_api.StateVariablePath.Arm.base_linear_velocity_tip_sensed(pos_part_name)
```

---

## 5. Production Stateless Force Skill Skeleton (`icon_api` + `IconSkillCanceller`)

```python
import datetime
from intrinsic.icon.actions import force_primitive_utils, stop_utils, tare_force_torque_sensor_utils
from intrinsic.icon.control.primitives.force_control.proto import force_primitives_pb2
from intrinsic.icon.equipment import equipment_utils
from intrinsic.icon.python import cancelation, icon_api
from intrinsic.manipulation.skills.force import contact_stiffness_pb2, utils
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface


class GuardedSeatSkill(skill_interface.Skill):
  """Stateless guarded contact & settle skill using ICON real-time reactions."""

  @classmethod
  def required_equipment(cls) -> dict[str, str]:
    return {"robot": "robot_arm"}

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    robot_node = context.get_kinematic_object_for_equipment("robot")
    return footprint_pb2.Footprint(
        object_reservation=[
            footprint_pb2.ObjectWorldReservation(
                type=footprint_pb2.ObjectWorldReservation.WRITE,
                object=robot_node.reference.by_name,
            )
        ]
    )

  def preview(self, request, context) -> None:
    return None

  def execute(self, request, context) -> None:
    handle = context.resource_handles["robot"]
    fc_params = utils.ForceControlParams.from_resource_handle(handle)
    icon_client = equipment_utils.init_icon_client(handle)
    pos_part = equipment_utils.get_position_part_name(handle)
    ft_part = equipment_utils.get_force_torque_sensor_part_name(handle)

    world = context.object_world
    robot_obj = world.get_kinematic_object(handle)
    tool_node = world.get_transform_node(request.params.tool)
    tip_t_tool = world.get_transform(robot_obj.get_single_iso_flange_frame(), tool_node)

    # Transform tool +Z search axis into robot base frame
    robot_t_tool = world.get_transform(robot_obj, tool_node)
    dir_in_base = robot_t_tool.rotation.rotate_point([0.0, 0.0, 1.0])

    min_force = 2.0 * utils.compute_projected_wrench_deadband_norm(
        fc_params.sensed_wrench_deadband, dir_in_base
    )
    target_force = float(request.params.contact_force)
    if not (min_force < target_force <= fc_params.excessive_force_threshold):
      raise skill_interface.SkillError(
          10201,
          f"contact_force ({target_force} N) must satisfy "
          f"{min_force:.2f} < F <= {fc_params.excessive_force_threshold:.2f} N.",
      )
    switch_force = max(0.5 * target_force, min_force)

    tare = tare_force_torque_sensor_utils.create_tare_force_torque_sensor_action(
        action_id=0, force_torque_sensor_part_name=ft_part, num_taring_cycles=100
    )
    task_params = force_primitive_utils.build_task_params(
        robot_tip_t_robot_tool=tip_t_tool,
        robot_base_t_task=data_types.Pose3.identity(),
        contact_stiffness=contact_stiffness_pb2.ContactStiffnessParams(
            default_contact_stiffness=contact_stiffness_pb2.CONTACT_STIFFNESS_MEDIUM
        ),
    )
    primitive = force_primitives_pb2.MakeContact(
        max_contact_force=target_force,
        motion_direction=force_primitives_pb2.Direction(
            vector=proto_conversion.ndarray_to_vector3_proto(dir_in_base)
        ),
    )
    approach = force_primitive_utils.create_make_contact_action(
        action_id=1,
        joint_position_part_name=pos_part,
        ft_sensor_part_name=ft_part,
        primitive=primitive,
        force_control_settings=fc_params,
        task_params=task_params,
        disable_reference_lowpass_filter=False,
    )
    stabilize = force_primitive_utils.create_make_contact_action(
        action_id=2,
        joint_position_part_name=pos_part,
        ft_sensor_part_name=ft_part,
        primitive=primitive,
        force_control_settings=fc_params,
        task_params=task_params,
        disable_reference_lowpass_filter=True,
    )
    stop = stop_utils.create_stop_action(action_id=3, joint_position_part_name=pos_part)

    with icon_client.start_session(
        [pos_part, ft_part], context=context.logging_context.data_logger_context
    ) as session:
      session.add_action_sequence([
          tare,
          (
              approach,
              icon_api.Condition.all_of([
                  icon_api.Condition.is_greater_than(
                      force_primitive_utils.StateVariables.ELAPSED_TIME_SECONDS, 0.05
                  ),
                  icon_api.Condition.is_greater_than(
                      force_primitive_utils.StateVariables.SENSED_FORCE, switch_force
                  ),
              ]),
          ),
          (
              stabilize,
              icon_api.Condition.all_of([
                  icon_api.Condition.is_greater_than(
                      force_primitive_utils.StateVariables.SENSED_FORCE, switch_force
                  ),
                  icon_api.Condition.is_true(
                      force_primitive_utils.StateVariables.IS_SETTLED
                  ),
              ]),
          ),
          stop,
      ])
      session.add_transition(
          stabilize,
          stop,
          icon_api.Condition.is_greater_than(
              force_primitive_utils.StateVariables.ELAPSED_TIME_SECONDS, 2.0
          ),
      )
      canceller = cancelation.IconSkillCanceller(
          session,
          context.canceller,
          tare,
          stop,
          success_condition=icon_api.Condition.is_true(stop_utils.StateVariables.IS_SETTLED),
      )
      canceller.start_and_wait(timeout_s=float(request.params.timeout_sec))
      if canceller.was_canceled():
        raise skill_interface.SkillCancelledError()
```
