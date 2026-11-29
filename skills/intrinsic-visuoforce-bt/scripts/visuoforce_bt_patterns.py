#!/usr/bin/env python3
"""Reusable SBL Visuoforce Behavior Tree Builders for Intrinsic Core.

Provides vendor-neutral `intrinsic.solutions.behavior_tree` (`bt`) factory
functions for combining collision-checked `move_robot` motions with resilient
`move_to_contact` force-torque seating, unloaded standoff re-tare recovery,
scoped contact collision exclusions, and linear retracts.
"""

from __future__ import annotations

import dataclasses
from typing import Any, Sequence


@dataclasses.dataclass(frozen=True)
class TouchdownSpec:
  """Parameters for a guarded `move_to_contact` operation from a standoff frame."""

  standoff_m: float = 0.03
  direction_tool_xyz: tuple[float, float, float] = (0.0, 0.0, 1.0)
  contact_force_n: float = 8.0
  timeout_s: float = 20.0
  retract_after_contact_m: float = 0.0
  max_tries: int = 2
  enable_sim_linear_fallback: bool = False


def create_transform_node_ref(
    object_name: str,
    frame_name: str | None = None,
) -> Any:
  """Builds an `object_world_refs_pb2.TransformNodeReference` by object & optional frame name."""
  from intrinsic.world.proto import object_world_refs_pb2

  if frame_name:
    return object_world_refs_pb2.TransformNodeReference(
        by_name=object_world_refs_pb2.TransformNodeReferenceByName(
            frame=object_world_refs_pb2.FrameReferenceByName(
                object_name=object_name,
                frame_name=frame_name,
            )
        )
    )
  return object_world_refs_pb2.TransformNodeReference(
      by_name=object_world_refs_pb2.TransformNodeReferenceByName(
          object=object_world_refs_pb2.ObjectReferenceByName(
              object_name=object_name,
          )
      )
  )


def build_scoped_collision_settings(
    solution: Any,
    excluded_pairs: Sequence[tuple[str, str]] | None,
) -> Any | None:
  """Builds `CollisionSettings` excluding existing world object pairs without disabling global checks."""
  if not excluded_pairs:
    return None
  from intrinsic.world.proto import (
      collision_action_pb2,
      collision_settings_pb2,
      object_world_refs_pb2,
  )

  world_names = set(dir(solution.world))
  valid = [
      (a, b)
      for a, b in excluded_pairs
      if (a in world_names or hasattr(solution.world, a))
      and (b in world_names or hasattr(solution.world, b))
  ]
  if not valid:
    return None

  rules = [
      collision_settings_pb2.CollisionSettings.CollisionRule(
          left=[
              collision_settings_pb2.ObjectOrEntityReference(
                  object=object_world_refs_pb2.ObjectReference(
                      by_name=object_world_refs_pb2.ObjectReferenceByName(
                          object_name=left_obj
                      )
                  )
              )
          ],
          right=[
              collision_settings_pb2.ObjectOrEntityReference(
                  object=object_world_refs_pb2.ObjectReference(
                      by_name=object_world_refs_pb2.ObjectReferenceByName(
                          object_name=right_obj
                      )
                  )
              )
          ],
          collision_action=collision_action_pb2.CollisionAction(is_excluded=True),
      )
      for left_obj, right_obj in valid
  ]
  return collision_settings_pb2.CollisionSettings(
      disable_collision_checking=False,
      collision_rules=rules,
  )


def build_move_cartesian_task(
    solution: Any,
    *,
    arm_part: Any,
    tool_ref: Any,
    target_object: str,
    target_frame: str | None = None,
    motion_type: str = "LINEAR",
    target_offset_xyz: tuple[float, float, float] | None = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    task_name: str | None = None,
) -> Any:
  """Builds a single-segment `move_robot` `bt.Task` with optional offset & collision rules."""
  from intrinsic.math.proto import point_pb2, pose_pb2, quaternion_pb2
  from intrinsic.motion_planning.proto.v1 import geometric_constraints_pb2
  from intrinsic.solutions import behavior_tree as bt

  move_skill = solution.skills.ai.intrinsic.move_robot
  motion_enum_cls = move_skill.intrinsic_proto.skills.MotionSegment.MotionType
  motion_enum = {
      "LINEAR": motion_enum_cls.LINEAR,
      "JOINT": motion_enum_cls.JOINT,
  }.get(motion_type.upper(), motion_enum_cls.ANY)

  pose_eq = geometric_constraints_pb2.PoseEquality(
      moving_frame=tool_ref,
      target_frame=create_transform_node_ref(target_object, target_frame),
  )
  if target_offset_xyz is not None:
    pose_eq.target_frame_offset.CopyFrom(
        pose_pb2.Pose(
            position=point_pb2.Point(
                x=float(target_offset_xyz[0]),
                y=float(target_offset_xyz[1]),
                z=float(target_offset_xyz[2]),
            ),
            orientation=quaternion_pb2.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
        )
    )

  seg_kwargs: dict[str, Any] = {
      "cartesian_pose": pose_eq,
      "motion_type": motion_enum,
  }
  col_settings = build_scoped_collision_settings(solution, excluded_collision_pairs)
  if col_settings is not None:
    seg_kwargs["collision_settings"] = col_settings

  segment = move_skill.intrinsic_proto.skills.MotionSegment(**seg_kwargs)
  target_label = f"{target_object}/{target_frame}" if target_frame else target_object
  return bt.Task(
      action=move_skill(motion_segments=[segment], arm_part=arm_part),
      name=task_name or f"Move to {target_label} ({motion_type})",
  )


def build_relative_tool_retract_task(
    solution: Any,
    *,
    arm_part: Any,
    tool_ref: Any,
    retract_distance_m: float,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    task_name: str | None = None,
) -> Any:
  """Builds a linear relative retract along tool `-Z` (`RelativePoseEquality`)."""
  from intrinsic.math.proto import point_pb2, pose_pb2, quaternion_pb2
  from intrinsic.motion_planning.proto.v1 import geometric_constraints_pb2
  from intrinsic.solutions import behavior_tree as bt

  move_skill = solution.skills.ai.intrinsic.move_robot
  motion_enum = move_skill.intrinsic_proto.skills.MotionSegment.MotionType.LINEAR
  dz = -abs(float(retract_distance_m))
  rel_pose = geometric_constraints_pb2.RelativePoseEquality(
      moving_frame=tool_ref,
      relative_pose=pose_pb2.Pose(
          position=point_pb2.Point(x=0.0, y=0.0, z=dz),
          orientation=quaternion_pb2.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
      ),
  )
  seg_kwargs: dict[str, Any] = {
      "relative_cartesian_pose": rel_pose,
      "motion_type": motion_enum,
  }
  col_settings = build_scoped_collision_settings(solution, excluded_collision_pairs)
  if col_settings is not None:
    seg_kwargs["collision_settings"] = col_settings

  segment = move_skill.intrinsic_proto.skills.MotionSegment(**seg_kwargs)
  return bt.Task(
      action=move_skill(motion_segments=[segment], arm_part=arm_part),
      name=task_name or f"Linear Retract ({abs(dz) * 100:.1f} cm, -Z Tool)",
  )


def build_resilient_seated_contact_nodes(
    solution: Any,
    *,
    arm_part: Any,
    robot_resource: Any,
    tool_object_name: str,
    tool_frame_name: str,
    target_object: str,
    target_frame: str,
    spec: TouchdownSpec,
    label: str = "Visuoforce Contact",
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
) -> list[Any]:
  """Builds `[standoff_approach, resilient_move_to_contact, optional_retract]` BT nodes.

  Guarantees that any retry of `move_to_contact` first moves linearly back to
  the unloaded `standoff_m` pose so `ActionId.TARE` never executes in contact.
  """
  from intrinsic.manipulation.skills.force import move_to_contact_pb2
  from intrinsic.math.proto import vector3_pb2
  from intrinsic.solutions import behavior_tree as bt

  tool_ref = create_transform_node_ref(tool_object_name, tool_frame_name)
  standoff_offset = (0.0, 0.0, -abs(float(spec.standoff_m)))

  approach_standoff = build_move_cartesian_task(
      solution,
      arm_part=arm_part,
      tool_ref=tool_ref,
      target_object=target_object,
      target_frame=target_frame,
      motion_type="LINEAR",
      target_offset_xyz=standoff_offset,
      excluded_collision_pairs=excluded_collision_pairs,
      task_name=f"{label}: Approach Unloaded Standoff ({target_object}/{target_frame})",
  )
  reapproach_standoff = build_move_cartesian_task(
      solution,
      arm_part=arm_part,
      tool_ref=tool_ref,
      target_object=target_object,
      target_frame=target_frame,
      motion_type="LINEAR",
      target_offset_xyz=standoff_offset,
      excluded_collision_pairs=excluded_collision_pairs,
      task_name=f"{label}: Recovery Re-Approach Standoff (Free-Space Tare)",
  )

  mtc_skill = solution.skills.ai.intrinsic.move_to_contact
  mtc_kwargs: dict[str, Any] = {
      "tool": tool_ref,
      "fixed_vector": move_to_contact_pb2.FixedVector(
          direction=vector3_pb2.Vector3(
              x=float(spec.direction_tool_xyz[0]),
              y=float(spec.direction_tool_xyz[1]),
              z=float(spec.direction_tool_xyz[2]),
          )
      ),
      "contact_force": float(spec.contact_force_n),
      "timeout_sec": float(spec.timeout_s),
  }
  if robot_resource is not None:
    mtc_kwargs["robot"] = robot_resource

  contact_task = bt.Task(
      action=mtc_skill(**mtc_kwargs),
      name=f"{label}: Compliant MoveToContact ({spec.contact_force_n:.1f} N)",
  )

  primary_node: Any = contact_task
  if spec.max_tries > 1:
    primary_node = bt.Retry(
        max_tries=int(spec.max_tries),
        child=contact_task,
        recovery=reapproach_standoff,
        name=f"{label}: Resilient Contact Retry",
    )

  if spec.enable_sim_linear_fallback:
    fallback_seat = build_move_cartesian_task(
        solution,
        arm_part=arm_part,
        tool_ref=tool_ref,
        target_object=target_object,
        target_frame=target_frame,
        motion_type="LINEAR",
        excluded_collision_pairs=excluded_collision_pairs,
        task_name=f"{label}: Sim-Only Linear Seat Fallback",
    )
    contact_stage: Any = bt.Fallback(
        tries=[
            bt.Fallback.Try(condition=None, node=primary_node),
            bt.Fallback.Try(condition=None, node=fallback_seat),
        ],
        name=f"{label}: Contact with Sim Fallback",
    )
  else:
    contact_stage = primary_node

  nodes: list[Any] = [approach_standoff, contact_stage]
  if spec.retract_after_contact_m > 0.0:
    nodes.append(
        build_relative_tool_retract_task(
            solution,
            arm_part=arm_part,
            tool_ref=tool_ref,
            retract_distance_m=spec.retract_after_contact_m,
            excluded_collision_pairs=excluded_collision_pairs,
            task_name=f"{label}: Post-Contact Micro-Retract",
        )
    )
  return nodes
