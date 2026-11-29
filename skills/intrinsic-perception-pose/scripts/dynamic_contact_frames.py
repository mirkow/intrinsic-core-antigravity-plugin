#!/usr/bin/env python3
"""Dynamic 6-DoF Perception-to-Force-Contact Frame Calculator for Intrinsic Core.

Transforms 6-DoF object pose estimates (`cam_t_target`) into `ObjectWorld`
coordinates (`root_t_target`), enforces `min_safe_z` collision safety gates,
selects symmetry-equivalent tool orientations closest to the current TCP pose
(preventing 180-deg / 2*pi wrist flips), and computes:
  1. `pre_contact` (unloaded free-space standoff frame where F/T taring runs)
  2. `contact` (nominal surface/grasp/datum frame)
  3. optional `insertion_goal` (seated depth frame along approach axis)

Zero external dependencies required (runs on any Python 3.10+ interpreter with
or without `numpy`, and works directly inside Intrinsic SBL `bt.PythonScript`).
"""

from __future__ import annotations

import dataclasses
import math
from typing import Any, Sequence

Mat3x3 = list[list[float]]


def _matmul3(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> Mat3x3:
  return [
      [sum(float(a[i][k]) * float(b[k][j]) for k in range(3)) for j in range(3)]
      for i in range(3)
  ]


def _matvec3(a: Sequence[Sequence[float]], v: Sequence[float]) -> tuple[float, float, float]:
  return (
      sum(float(a[0][k]) * float(v[k]) for k in range(3)),
      sum(float(a[1][k]) * float(v[k]) for k in range(3)),
      sum(float(a[2][k]) * float(v[k]) for k in range(3)),
  )


@dataclasses.dataclass(frozen=True)
class ContactFramePlan:
  """Computed root-frame poses `(pos_xyz, quat_xyzw)` for visuoforce execution."""

  root_t_target_pos: tuple[float, float, float]
  root_t_target_quat_xyzw: tuple[float, float, float, float]
  pre_contact_pos: tuple[float, float, float]
  contact_pos: tuple[float, float, float]
  insertion_goal_pos: tuple[float, float, float]
  tool_quat_xyzw: tuple[float, float, float, float]
  approach_dir_in_root: tuple[float, float, float]


def normalize_quat_xyzw(q: Sequence[float]) -> tuple[float, float, float, float]:
  """Normalizes `[qx, qy, qz, qw]` to unit norm (`< 1e-12` for `icon.Transform`)."""
  vals = [float(x) for x in q]
  if len(vals) != 4:
    raise ValueError(f"Quaternion must have 4 elements [x, y, z, w], got {len(vals)}.")
  n = math.sqrt(sum(c * c for c in vals))
  if math.isclose(n, 0.0, abs_tol=1e-12):
    raise ValueError("Cannot normalize zero-norm quaternion.")
  return (vals[0] / n, vals[1] / n, vals[2] / n, vals[3] / n)


def quat_to_rotmat_xyzw(q: Sequence[float]) -> Mat3x3:
  """Converts `[qx, qy, qz, qw]` into a 3x3 rotation matrix."""
  x, y, z, w = normalize_quat_xyzw(q)
  xx, yy, zz = x * x, y * y, z * z
  xy, xz, yz = x * y, x * z, y * z
  wx, wy, wz = w * x, w * y, w * z
  return [
      [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
      [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
      [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
  ]


def rotmat_to_quat_xyzw(r: Sequence[Sequence[float]]) -> tuple[float, float, float, float]:
  """Converts a proper 3x3 rotation matrix to unit `[qx, qy, qz, qw]`."""
  if len(r) != 3 or any(len(row) != 3 for row in r):
    raise ValueError("Expected (3, 3) rotation matrix.")
  m00, m01, m02 = float(r[0][0]), float(r[0][1]), float(r[0][2])
  m10, m11, m12 = float(r[1][0]), float(r[1][1]), float(r[1][2])
  m20, m21, m22 = float(r[2][0]), float(r[2][1]), float(r[2][2])
  trace = m00 + m11 + m22
  if trace > 0.0:
    s = 0.5 / math.sqrt(trace + 1.0)
    w = 0.25 / s
    x = (m21 - m12) * s
    y = (m02 - m20) * s
    z = (m10 - m01) * s
  elif m00 > m11 and m00 > m22:
    s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
    w = (m21 - m12) / s
    x = 0.25 * s
    y = (m01 + m10) / s
    z = (m02 + m20) / s
  elif m11 > m22:
    s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
    w = (m02 - m20) / s
    x = (m01 + m10) / s
    y = 0.25 * s
    z = (m12 + m21) / s
  else:
    s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
    w = (m10 - m01) / s
    x = (m02 + m20) / s
    y = (m12 + m21) / s
    z = 0.25 * s
  return normalize_quat_xyzw((x, y, z, w))


def multiply_poses(
    pos_a: Sequence[float],
    quat_a_xyzw: Sequence[float],
    pos_b: Sequence[float],
    quat_b_xyzw: Sequence[float],
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
  """Computes `T_ac = T_ab * T_bc` in `(pos_xyz, quat_xyzw)` representation."""
  r_a = quat_to_rotmat_xyzw(quat_a_xyzw)
  r_b = quat_to_rotmat_xyzw(quat_b_xyzw)
  rot_tb = _matvec3(r_a, pos_b)
  t_c = (
      float(pos_a[0]) + rot_tb[0],
      float(pos_a[1]) + rot_tb[1],
      float(pos_a[2]) + rot_tb[2],
  )
  q_c = rotmat_to_quat_xyzw(_matmul3(r_a, r_b))
  return (t_c, q_c)


def select_closest_symmetry_tool_quat(
    nominal_tool_rot: Sequence[Sequence[float]],
    symmetry_fold: int = 2,
    current_tool_quat_xyzw: Sequence[float] | None = None,
) -> tuple[float, float, float, float]:
  """Generates `C_k` yaw-symmetric tool orientations around tool Z and picks closest to current TCP."""
  if symmetry_fold < 1:
    raise ValueError(f"symmetry_fold must be >= 1, got {symmetry_fold}.")
  candidates: list[tuple[float, float, float, float]] = []
  for k in range(symmetry_fold):
    angle = (2.0 * math.pi * k) / symmetry_fold
    ca, sa = math.cos(angle), math.sin(angle)
    r_z = [[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]]
    q = rotmat_to_quat_xyzw(_matmul3(nominal_tool_rot, r_z))
    candidates.append(q)

  if current_tool_quat_xyzw is None:
    return candidates[0]

  cur_q = normalize_quat_xyzw(current_tool_quat_xyzw)

  def _abs_dot(q1: Sequence[float], q2: Sequence[float]) -> float:
    return abs(sum(float(q1[i]) * float(q2[i]) for i in range(4)))

  best_q = max(candidates, key=lambda c: _abs_dot(c, cur_q))
  raw_dot = sum(best_q[i] * cur_q[i] for i in range(4))
  if raw_dot < 0.0:
    best_q = (-best_q[0], -best_q[1], -best_q[2], -best_q[3])
  return normalize_quat_xyzw(best_q)


def plan_contact_frames_from_estimate(
    *,
    cam_t_target_pos: Sequence[float],
    cam_t_target_quat_xyzw: Sequence[float],
    root_t_cam_pos: Sequence[float] = (0.0, 0.0, 0.0),
    root_t_cam_quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
    standoff_distance_m: float = 0.03,
    insertion_depth_m: float = 0.0,
    min_safe_z: float = 0.0,
    top_down_grasp: bool = True,
    symmetry_fold: int = 2,
    current_tool_quat_xyzw: Sequence[float] | None = None,
) -> ContactFramePlan:
  """Computes `root_t_target`, standoff `pre_contact`, `contact`, and `insertion_goal` frames.

  Tool convention matches Intrinsic Core / OMTS (`+Z` tool points along the
  contact / insertion search vector, so `pre_contact` sits at `-standoff * z_tool`
  and `insertion_goal` sits at `+insertion_depth * z_tool`).
  """
  if standoff_distance_m < 0.0:
    raise ValueError(f"standoff_distance_m must be >= 0, got {standoff_distance_m}.")
  if insertion_depth_m < 0.0:
    raise ValueError(f"insertion_depth_m must be >= 0, got {insertion_depth_m}.")

  root_pos, root_quat = multiply_poses(
      root_t_cam_pos,
      root_t_cam_quat_xyzw,
      cam_t_target_pos,
      cam_t_target_quat_xyzw,
  )
  if root_pos[2] < min_safe_z:
    raise ValueError(
        f"Perceived target Z ({root_pos[2]:.4f} m) is below min_safe_z ({min_safe_z:.4f} m)."
    )

  r_target = quat_to_rotmat_xyzw(root_quat)
  if top_down_grasp:
    ax = _matvec3(r_target, (1.0, 0.0, 0.0))
    az = _matvec3(r_target, (0.0, 0.0, 1.0))
    hx, hy = (ax[0], ax[1]) if abs(ax[2]) < 0.7 else (az[0], az[1])
    yaw = math.atan2(hy, hx)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # Columns: x_tool = [cy, sy, 0], y_tool = [sy, -cy, 0], z_tool = [0, 0, -1] (det = +1)
    nominal_tool_rot: Mat3x3 = [
        [cy, sy, 0.0],
        [sy, -cy, 0.0],
        [0.0, 0.0, -1.0],
    ]
  else:
    r_flip_x: Mat3x3 = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
    nominal_tool_rot = _matmul3(r_target, r_flip_x)

  tool_quat = select_closest_symmetry_tool_quat(
      nominal_tool_rot,
      symmetry_fold=symmetry_fold,
      current_tool_quat_xyzw=current_tool_quat_xyzw,
  )
  r_tool = quat_to_rotmat_xyzw(tool_quat)
  z_tool = (r_tool[0][2], r_tool[1][2], r_tool[2][2])

  s_d = float(standoff_distance_m)
  i_d = float(insertion_depth_m)
  pre_pos = (
      root_pos[0] - s_d * z_tool[0],
      root_pos[1] - s_d * z_tool[1],
      root_pos[2] - s_d * z_tool[2],
  )
  ins_pos = (
      root_pos[0] + i_d * z_tool[0],
      root_pos[1] + i_d * z_tool[1],
      root_pos[2] + i_d * z_tool[2],
  )

  return ContactFramePlan(
      root_t_target_pos=root_pos,
      root_t_target_quat_xyzw=root_quat,
      pre_contact_pos=pre_pos,
      contact_pos=root_pos,
      insertion_goal_pos=ins_pos,
      tool_quat_xyzw=tool_quat,
      approach_dir_in_root=z_tool,
  )


def update_sbl_world_contact_frames(
    world: Any,
    plan: ContactFramePlan,
    *,
    parent_object_name: str = "root",
    pre_contact_frame_name: str = "pre_contact",
    contact_frame_name: str = "contact",
    insertion_frame_name: str | None = None,
) -> None:
  """Creates or updates `pre_contact`, `contact` (and optional `insertion_goal`) in SBL `ObjectWorld`."""
  from intrinsic.math.python import data_types  # Lazy import for offline unit-testability

  parent_obj = getattr(world, parent_object_name)
  existing = (
      set(parent_obj.list_frames())
      if hasattr(parent_obj, "list_frames")
      else set()
  )

  frames_to_write: list[tuple[str, tuple[float, float, float]]] = [
      (pre_contact_frame_name, plan.pre_contact_pos),
      (contact_frame_name, plan.contact_pos),
  ]
  if insertion_frame_name:
    frames_to_write.append((insertion_frame_name, plan.insertion_goal_pos))

  rot = data_types.Rotation3(data_types.Quaternion(list(plan.tool_quat_xyzw)))
  for fname, pos in frames_to_write:
    pose = data_types.Pose3(rotation=rot, translation=list(pos))
    if fname in existing or hasattr(parent_obj, fname):
      world.update_transform(
          node_a=parent_obj,
          node_b=getattr(parent_obj, fname),
          a_t_b=pose,
      )
    else:
      world.create_frame(frame_name=fname, parent=parent_obj, parent_t_frame=pose)
