# SBL Behavior Trees, `move_robot` Constraints & CEL Wiring Reference

## 1. Connecting, Resources & World State Synchronization

```python
from intrinsic.solutions import behavior_tree as bt, deployments, worlds

solution = deployments.connect(address="localhost:17080")  # Never pass org with address!
solution.update_skills()

# Safe resource lookup (never call len(solution.resources) or iterate directly):
available_resources = dir(solution.resources)
camera = solution.resources["orbbec_camera"]
perception = solution.resources["nvidia_pose_estimator_service"]

# Run tree while syncing belief world ("world") edits into Gazebo ("sim_world"):
solution.executive.run(
    tree,
    start_from_world_state=worlds.EditWorldId.BELIEF,
)
```

---

## 2. Passing Skill Outputs via Blackboard & `bt.PythonScript` (`proto_builder`)

Pass upstream perception outputs (`estimate_action.result.estimates[0].root_t_target`) directly into a `bt.PythonScript` node using `solution.proto_builder.create_signature_with_args`:

```python
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import proto_building as pb

first_est = estimate_action.result.estimates[0].root_t_target
sig = solution.proto_builder.create_signature_with_args(
    parameters=pb.MessageSpec(
        fields=[
            pb.FieldSpec(type="float", name="pos_x", number=1, arg=first_est.position.x),
            pb.FieldSpec(type="float", name="pos_y", number=2, arg=first_est.position.y),
            pb.FieldSpec(type="float", name="pos_z", number=3, arg=first_est.position.z),
            pb.FieldSpec(type="float", name="ori_x", number=4, arg=first_est.orientation.x),
            pb.FieldSpec(type="float", name="ori_y", number=5, arg=first_est.orientation.y),
            pb.FieldSpec(type="float", name="ori_z", number=6, arg=first_est.orientation.z),
            pb.FieldSpec(type="float", name="ori_w", number=7, arg=first_est.orientation.w),
        ]
    )
)
frame_update_task = bt.Task(
    action=bt.PythonScript(signature_with_args=sig, function_body=script_source_str),
    name="Update Dynamic Standoff & Contact Frames",
)
```

---

## 3. `move_robot` Geometric Constraints & $2\pi$ Wrist-Flip Prevention

- **Exact 6-DoF alignment (`PoseEquality`)**: Aligns `moving_frame` (`tool/tcp`) to `target_frame` (`root/pre_contact`) with optional `target_frame_offset`.
- **Yaw-free symmetric tool approach (`PositionEquality` + `RotationCone`)**: For cylindrical pins, suction cups, or symmetric probes where tool Z roll does not matter, intersect `PositionEquality` with `RotationCone` (`cone_opening_half_angle = 0.0` for strict verticality with free Z spin) inside `ConstraintIntersection` to expand IK reachability.
- **Relative tool-frame motion (`RelativePoseEquality`)**: Ideal for post-contact `-Z` linear retracts (`translation=(0, 0, -0.03)`).
- **Preventing $2\pi$ wrist flips on `LINEAR` approach/retract**:
  If a `LINEAR` segment fails with `maximum_absolute_joint_configuration_error` near `6.283 rad`, the prior `ANY` move chose an IK branch near a wrist joint limit (`q_5 ~ ±3π/2`). Set `prefer_same_branch=True` or `ensure_same_branch=True` in `IKOptions`, and use closest-quaternion symmetry selection ([`dynamic_contact_frames.py`](../../intrinsic-perception-pose/scripts/dynamic_contact_frames.py)).
- **Dynamic frame cache bypass**: Set `skip_fuzzy_cache_check=True` in `MotionPlanningOptions` when planning to frames mutated at runtime by perception so `PlanTrajectoryCache` never serves a stale path.
