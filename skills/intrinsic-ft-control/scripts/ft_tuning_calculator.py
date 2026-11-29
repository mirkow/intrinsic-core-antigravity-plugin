#!/usr/bin/env python3
"""ICON Force-Torque & Admittance Tuning Calculator for Intrinsic Core.

Implements the exact mathematical formulas from `intrinsic-core`:
  - Projected wrench deadband norm & minimum valid contact force (2x margin)
  - Surdilovic (ICRA 1996, Benady Eq. 22) overdamped 6x6 damping matrix
    matching `intrinsic/icon/control/algorithms/overdamping.cc` (`kMockStiffness = 1234.0`)
  - Orthogonal nullspace 6x6 directional stiffness matrix matching
    `intrinsic/icon/control/algorithms/directional_stiffness.cc`
  - Expected steady-state free-space approach velocity `v = D_trans^-1 * F_ref`
  - `HalForceTorqueSensorPartConfig` textproto snippet generation

Zero external dependencies required (runs on any Python 3.10+ interpreter with
or without `numpy`, and accepts both Python sequences and `numpy.ndarray`).
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
from typing import Sequence

Matrix6x6 = list[list[float]]

# Preset contact stiffness constants from `contact_stiffness.proto` (N/m)
CONTACT_STIFFNESS_PRESETS: dict[str, float] = {
    "LOW": 5_000.0,
    "MEDIUM": 60_000.0,
    "HIGH": 100_000.0,
}

# Exact internal mock virtual contact stiffness from `overdamping.cc`
_K_MOCK_STIFFNESS = 1234.0
_MIN_STIFFNESS = 1.0e-12
_STOP_FORCE_RATIO = 0.5


def _to_vec3(v: Sequence[float], name: str) -> tuple[float, float, float]:
  vals = [float(x) for x in v]
  if len(vals) != 3:
    raise ValueError(f"{name} must have length 3, got {len(vals)}.")
  if not all(math.isfinite(x) for x in vals):
    raise ValueError(f"{name} contains non-finite values.")
  return (vals[0], vals[1], vals[2])


def _to_mat6x6(m: Sequence[Sequence[float]], name: str = "matrix") -> Matrix6x6:
  rows = [[float(x) for x in row] for row in m]
  if len(rows) != 6 or any(len(r) != 6 for r in rows):
    raise ValueError(f"{name} must have exact shape (6, 6).")
  if not all(math.isfinite(x) for r in rows for x in r):
    raise ValueError(f"{name} contains non-finite values.")
  return rows


def diag6(values: Sequence[float]) -> Matrix6x6:
  """Constructs a 6x6 diagonal matrix from 6 diagonal entries."""
  vals = [float(x) for x in values]
  if len(vals) != 6:
    raise ValueError(f"Expected 6 diagonal values, got {len(vals)}.")
  return [[vals[i] if i == j else 0.0 for j in range(6)] for i in range(6)]


def _jacobi_spd_sqrt_6x6(a: Matrix6x6) -> Matrix6x6:
  """Computes symmetric positive-definite matrix square root `A^(1/2)` in pure Python."""
  for i in range(6):
    for j in range(i + 1, 6):
      if abs(a[i][j] - a[j][i]) > 1e-9:
        raise ValueError("virtual_inertia_6x6 must be symmetric positive-definite.")

  d = [row[:] for row in a]
  v = diag6([1.0] * 6)

  for _ in range(64):
    max_off = 0.0
    p, q = 0, 1
    for i in range(6):
      for j in range(i + 1, 6):
        if abs(d[i][j]) > max_off:
          max_off = abs(d[i][j])
          p, q = i, j
    if max_off < 1e-14:
      break
    tau = (d[q][q] - d[p][p]) / (2.0 * d[p][q])
    t = math.copysign(1.0 / (abs(tau) + math.sqrt(1.0 + tau * tau)), tau)
    c = 1.0 / math.sqrt(1.0 + t * t)
    s = t * c
    app, aqq, apq = d[p][p], d[q][q], d[p][q]
    d[p][p] = app - t * apq
    d[q][q] = aqq + t * apq
    d[p][q] = d[q][p] = 0.0
    for k in range(6):
      if k != p and k != q:
        dkp, dkq = d[k][p], d[k][q]
        d[k][p] = d[p][k] = c * dkp - s * dkq
        d[k][q] = d[q][k] = s * dkp + c * dkq
      vkp, vkq = v[k][p], v[k][q]
      v[k][p] = c * vkp - s * vkq
      v[k][q] = s * vkp + c * vkq

  eigvals = [d[i][i] for i in range(6)]
  if any(ev <= 0.0 for ev in eigvals):
    raise ValueError("virtual_inertia_6x6 must be strictly positive-definite.")
  sqrt_ev = [math.sqrt(ev) for ev in eigvals]

  out = diag6([0.0] * 6)
  for i in range(6):
    for j in range(6):
      out[i][j] = sum(v[i][k] * sqrt_ev[k] * v[j][k] for k in range(6))
  return out


def _solve_3x3(a: Sequence[Sequence[float]], b: Sequence[float]) -> tuple[float, float, float]:
  """Solves a 3x3 linear system `A x = b` with partial pivoting."""
  aug = [[float(a[i][0]), float(a[i][1]), float(a[i][2]), float(b[i])] for i in range(3)]
  for col in range(3):
    piv = max(range(col, 3), key=lambda r: abs(aug[r][col]))
    if abs(aug[piv][col]) < 1e-15:
      raise ValueError("Singular 3x3 translational damping block.")
    aug[col], aug[piv] = aug[piv], aug[col]
    for row in range(col + 1, 3):
      factor = aug[row][col] / aug[col][col]
      for k in range(col, 4):
        aug[row][k] -= factor * aug[col][k]
  x = [0.0, 0.0, 0.0]
  for i in range(2, -1, -1):
    x[i] = (aug[i][3] - sum(aug[i][j] * x[j] for j in range(i + 1, 3))) / aug[i][i]
  return (x[0], x[1], x[2])


@dataclasses.dataclass(frozen=True)
class FtTuningReport:
  """Validated force-torque admittance parameters and derived matrices."""

  motion_direction_unit: tuple[float, float, float]
  projected_deadband_n: float
  min_contact_force_n: float
  stop_switching_force_n: float
  contact_force_n: float
  excessive_force_threshold_n: float
  environment_stiffness_n_per_m: float
  expected_approach_speed_m_per_s: float
  expected_approach_velocity_mps: tuple[float, float, float]
  virtual_inertia_6x6: Matrix6x6
  directional_stiffness_6x6: Matrix6x6
  overdamped_damping_6x6: Matrix6x6
  warnings: tuple[str, ...]

  def to_dict(self) -> dict[str, object]:
    return {
        "motion_direction_unit": [round(v, 6) for v in self.motion_direction_unit],
        "projected_deadband_n": round(self.projected_deadband_n, 6),
        "min_contact_force_n": round(self.min_contact_force_n, 6),
        "stop_switching_force_n": round(self.stop_switching_force_n, 6),
        "contact_force_n": round(self.contact_force_n, 6),
        "excessive_force_threshold_n": round(self.excessive_force_threshold_n, 6),
        "environment_stiffness_n_per_m": round(self.environment_stiffness_n_per_m, 3),
        "expected_approach_speed_m_per_s": round(
            self.expected_approach_speed_m_per_s, 6
        ),
        "expected_approach_velocity_mps": [
            round(v, 6) for v in self.expected_approach_velocity_mps
        ],
        "virtual_inertia_diag": [
            round(self.virtual_inertia_6x6[i][i], 6) for i in range(6)
        ],
        "directional_stiffness_row_major_36": [
            round(x, 6) for row in self.directional_stiffness_6x6 for x in row
        ],
        "overdamped_damping_diag": [
            round(self.overdamped_damping_6x6[i][i], 6) for i in range(6)
        ],
        "warnings": list(self.warnings),
    }


def compute_projected_wrench_deadband_norm(
    deadband_force_xyz: Sequence[float],
    motion_direction_in_base: Sequence[float],
) -> float:
  """Matches `utils.compute_projected_wrench_deadband_norm` in `intrinsic-core`."""
  db = _to_vec3(deadband_force_xyz, "deadband_force_xyz")
  d = _to_vec3(motion_direction_in_base, "motion_direction_in_base")
  if any(c < 0.0 for c in db):
    raise ValueError("sensed_wrench_deadband components must be non-negative.")
  norm_d = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
  if math.isclose(norm_d, 0.0, abs_tol=1e-12):
    raise ValueError("motion_direction_in_base cannot be the zero vector.")
  d_hat = (d[0] / norm_d, d[1] / norm_d, d[2] / norm_d)
  return math.sqrt(sum((db[i] * d_hat[i]) ** 2 for i in range(3)))


def compute_directional_stiffness_6x6(
    motion_direction_in_base: Sequence[float],
    translational_stiffness_nullspace: float = 300.0,
    rotational_stiffness_nullspace: float = 25.0,
) -> Matrix6x6:
  """Computes 6x6 Cartesian stiffness with 0 along motion_direction.

  Matches `intrinsic/icon/control/algorithms/directional_stiffness.cc`:
    K_trans = k_t * (I_3 - d_hat @ d_hat^T)
    K_rot   = k_r * I_3
  """
  if translational_stiffness_nullspace < 0.0 or rotational_stiffness_nullspace < 0.0:
    raise ValueError("Nullspace stiffness values must be non-negative.")
  d = _to_vec3(motion_direction_in_base, "motion_direction_in_base")
  norm_d = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
  if math.isclose(norm_d, 0.0, abs_tol=1e-12):
    raise ValueError("motion_direction_in_base cannot be the zero vector.")
  dh = (d[0] / norm_d, d[1] / norm_d, d[2] / norm_d)

  stiffness = diag6([0.0] * 6)
  kt = float(translational_stiffness_nullspace)
  kr = float(rotational_stiffness_nullspace)
  for i in range(3):
    for j in range(3):
      stiffness[i][j] = kt * ((1.0 if i == j else 0.0) - dh[i] * dh[j])
    stiffness[3 + i][3 + i] = kr
  return stiffness


def compute_surdilovic_overdamping_6x6(
    virtual_inertia_6x6: Sequence[Sequence[float]],
    environment_stiffness: float,
    criterion: str = "benady",
) -> Matrix6x6:
  """Computes 6x6 overdamped Cartesian damping matrix matching `overdamping.cc`."""
  m_mat = _to_mat6x6(virtual_inertia_6x6, "virtual_inertia_6x6")
  if environment_stiffness < _MIN_STIFFNESS:
    raise ValueError(
        f"environment_stiffness must be >= {_MIN_STIFFNESS}, got {environment_stiffness}."
    )

  m_sqrt = _jacobi_spd_sqrt_6x6(m_mat)
  crit_scale = 2.0 * math.sqrt(_K_MOCK_STIFFNESS)
  kappa = float(environment_stiffness) / _K_MOCK_STIFFNESS

  crit_key = criterion.lower()
  if crit_key == "benady":
    coeff = math.sqrt(1.0 + kappa)
  elif crit_key == "hinfinity":
    coeff = 0.5 * (math.sqrt(1.0 + 2.0 * kappa) - 1.0)
  elif crit_key == "spr":
    coeff = 0.5 * (math.sqrt(1.0 + kappa) - 1.0)
  else:
    raise ValueError(f"Unknown overdamping criterion '{criterion}'.")

  factor = crit_scale * coeff
  return [[m_sqrt[i][j] * factor for j in range(6)] for i in range(6)]


def validate_matrix6d_row_major(matrix: Sequence[Sequence[float]]) -> list[float]:
  """Validates strict (6, 6) shape before row-major serialization for `Matrix6d`."""
  m = _to_mat6x6(matrix, "Matrix6d")
  return [x for row in m for x in row]


def evaluate_ft_tuning(
    *,
    contact_force_n: float,
    motion_direction_in_base: Sequence[float] = (0.0, 0.0, 1.0),
    deadband_force_xyz: Sequence[float] = (0.5, 0.5, 0.5),
    excessive_force_threshold_n: float = 50.0,
    virtual_translational_inertia_kg: float = 7.0,
    virtual_rotational_inertia_kgm2: float = 7.0,
    physical_payload_mass_kg: float | None = None,
    contact_stiffness_n_per_m: float = 60_000.0,
    translational_nullspace_stiffness: float = 300.0,
    rotational_nullspace_stiffness: float = 25.0,
    max_translational_velocity_mps: float | None = 0.25,
) -> FtTuningReport:
  """Validates F/T thresholds, computes matrices, and checks velocity limits."""
  if contact_force_n <= 0.0:
    raise ValueError(f"contact_force_n must be > 0, got {contact_force_n}.")
  if contact_force_n > excessive_force_threshold_n:
    raise ValueError(
        f"contact_force_n ({contact_force_n} N) exceeds "
        f"excessive_force_threshold_n ({excessive_force_threshold_n} N)."
    )

  d = _to_vec3(motion_direction_in_base, "motion_direction_in_base")
  norm_d = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
  if math.isclose(norm_d, 0.0, abs_tol=1e-12):
    raise ValueError("motion_direction_in_base cannot be the zero vector.")
  d_hat = (d[0] / norm_d, d[1] / norm_d, d[2] / norm_d)

  proj_db = compute_projected_wrench_deadband_norm(deadband_force_xyz, d_hat)
  min_contact_force = 2.0 * proj_db
  if contact_force_n <= min_contact_force:
    raise ValueError(
        f"contact_force_n ({contact_force_n:.3f} N) must strictly exceed "
        f"2 * projected_wrench_deadband_norm ({min_contact_force:.3f} N) "
        "or contact will be masked by the deadband."
    )

  stop_switching_force = max(contact_force_n * _STOP_FORCE_RATIO, min_contact_force)
  virtual_inertia = diag6([
      float(virtual_translational_inertia_kg),
      float(virtual_translational_inertia_kg),
      float(virtual_translational_inertia_kg),
      float(virtual_rotational_inertia_kgm2),
      float(virtual_rotational_inertia_kgm2),
      float(virtual_rotational_inertia_kgm2),
  ])
  stiffness_6x6 = compute_directional_stiffness_6x6(
      d_hat,
      translational_stiffness_nullspace=translational_nullspace_stiffness,
      rotational_stiffness_nullspace=rotational_nullspace_stiffness,
  )
  damping_6x6 = compute_surdilovic_overdamping_6x6(
      virtual_inertia, contact_stiffness_n_per_m
  )

  f_vec = (
      d_hat[0] * float(contact_force_n),
      d_hat[1] * float(contact_force_n),
      d_hat[2] * float(contact_force_n),
  )
  d_3x3 = [row[:3] for row in damping_6x6[:3]]
  v_vec = _solve_3x3(d_3x3, f_vec)
  v_speed = math.sqrt(v_vec[0] ** 2 + v_vec[1] ** 2 + v_vec[2] ** 2)

  warnings: list[str] = []
  if (
      physical_payload_mass_kg is not None
      and virtual_translational_inertia_kg <= physical_payload_mass_kg
  ):
    warnings.append(
        f"virtual_translational_inertia ({virtual_translational_inertia_kg} kg) "
        f"must exceed physical payload mass ({physical_payload_mass_kg} kg) for "
        "admittance passivity."
    )
  if (
      max_translational_velocity_mps is not None
      and v_speed > max_translational_velocity_mps
  ):
    warnings.append(
        f"Expected free-space approach speed ({v_speed:.4f} m/s) exceeds "
        f"max_translational_velocity ({max_translational_velocity_mps:.4f} m/s); "
        "CartesianAdmittanceAction / move_to_contact will reject parameters. "
        "Lower contact_force or increase contact_stiffness / virtual_inertia."
    )
  if v_speed < 0.002:
    warnings.append(
        f"Expected approach speed is very slow ({v_speed * 1000:.2f} mm/s); "
        "ensure standoff distance is small (1-2 cm) or timeout_sec is generous."
    )

  return FtTuningReport(
      motion_direction_unit=d_hat,
      projected_deadband_n=proj_db,
      min_contact_force_n=min_contact_force,
      stop_switching_force_n=stop_switching_force,
      contact_force_n=float(contact_force_n),
      excessive_force_threshold_n=float(excessive_force_threshold_n),
      environment_stiffness_n_per_m=float(contact_stiffness_n_per_m),
      expected_approach_speed_m_per_s=v_speed,
      expected_approach_velocity_mps=v_vec,
      virtual_inertia_6x6=virtual_inertia,
      directional_stiffness_6x6=stiffness_6x6,
      overdamped_damping_6x6=damping_6x6,
      warnings=tuple(warnings),
  )


def render_hal_ft_part_textproto(
    *,
    part_key: str = "ft_sensor",
    module_name: str = "ur_module",
    world_robot_collection_name: str | None = None,
    target_link_name: str = "wrist_3_link",
    ft_sensor_link_name: str = "InternalForceTorqueSensor",
    excessive_force_threshold: float = 50.0,
    excessive_torque_threshold: float = 8.5,
    virtual_translational_inertia: float = 7.0,
    virtual_rotational_inertia: float = 1.0,
    deadband_force: Sequence[float] = (0.5, 0.5, 0.5),
    deadband_torque: Sequence[float] = (0.05, 0.05, 0.05),
) -> str:
  """Renders a valid `HalForceTorqueSensorPartConfig` block for `icon_config.textproto`."""
  collection = world_robot_collection_name or module_name
  return f"""parts_by_name {{
  key: "{part_key}"
  value {{
    part_type_name: "HalForceTorqueSensorPart"
    config {{
      [type.googleapis.com/intrinsic_proto.icon.HalForceTorqueSensorPartConfig] {{
        force_torque_state {{
          module_name: "{module_name}"
          interface_name: "force_torque_status"
        }}
        force_torque_command {{
          module_name: "{module_name}"
          interface_name: "force_torque_command"
        }}
        world_robot_collection_name: "{collection}"
        joint_position_state {{
          module_name: "{module_name}"
          interface_name: "joint_position_state"
        }}
        joint_velocity_state {{
          module_name: "{module_name}"
          interface_name: "joint_velocity_state"
        }}
        target_link_name: "{target_link_name}"
        ft_sensor_link_name: "{ft_sensor_link_name}"
        force_control_settings {{
          excessive_force_threshold: {excessive_force_threshold}
          excessive_torque_threshold: {excessive_torque_threshold}
          virtual_translational_inertia: {virtual_translational_inertia}
          virtual_rotational_inertia: {virtual_rotational_inertia}
          sensed_wrench_deadband {{
            x: {deadband_force[0]}
            y: {deadband_force[1]}
            z: {deadband_force[2]}
            rx: {deadband_torque[0]}
            ry: {deadband_torque[1]}
            rz: {deadband_torque[2]}
          }}
        }}
      }}
    }}
    safety_action_type_name: "intrinsic.empty"
  }}
}}"""


def _parse_stiffness(val: str) -> float:
  upper = val.strip().upper()
  if upper in CONTACT_STIFFNESS_PRESETS:
    return CONTACT_STIFFNESS_PRESETS[upper]
  return float(val)


def main(argv: Sequence[str] | None = None) -> int:
  parser = argparse.ArgumentParser(
      description="Validate ICON F/T admittance parameters and compute damping/stiffness."
  )
  parser.add_argument("--contact-force", type=float, required=True, help="Target contact force (N)")
  parser.add_argument(
      "--direction",
      type=float,
      nargs=3,
      default=[0.0, 0.0, 1.0],
      metavar=("DX", "DY", "DZ"),
      help="Motion direction vector in base frame",
  )
  parser.add_argument(
      "--deadband-force",
      type=float,
      nargs=3,
      default=[0.5, 0.5, 0.5],
      metavar=("FX", "FY", "FZ"),
      help="Sensed force deadband (N)",
  )
  parser.add_argument(
      "--deadband-torque",
      type=float,
      nargs=3,
      default=[0.05, 0.05, 0.05],
      metavar=("RX", "RY", "RZ"),
      help="Sensed torque deadband (N*m)",
  )
  parser.add_argument("--max-force", type=float, default=50.0, help="excessive_force_threshold (N)")
  parser.add_argument("--max-torque", type=float, default=8.5, help="excessive_torque_threshold (N*m)")
  parser.add_argument("--virtual-mass", type=float, default=7.0, help="virtual_translational_inertia (kg)")
  parser.add_argument("--virtual-rot-inertia", type=float, default=1.0, help="virtual_rotational_inertia (kg*m^2)")
  parser.add_argument("--payload-mass", type=float, default=None, help="Physical EOAT + part mass (kg)")
  parser.add_argument(
      "--contact-stiffness",
      type=_parse_stiffness,
      default=60_000.0,
      help="Environment contact stiffness in N/m or preset (LOW=5000, MEDIUM=60000, HIGH=100000)",
  )
  parser.add_argument("--nullspace-trans-stiffness", type=float, default=300.0, help="Orthogonal spring (N/m)")
  parser.add_argument("--nullspace-rot-stiffness", type=float, default=25.0, help="Rotational spring (N*m/rad)")
  parser.add_argument("--max-speed", type=float, default=0.25, help="Max Cartesian translational speed (m/s)")
  parser.add_argument("--module-name", default="ur_module", help="Hardware module name for textproto output")
  parser.add_argument("--emit-textproto", action="store_true", help="Print HalForceTorqueSensorPart textproto")
  args = parser.parse_args(argv)

  report = evaluate_ft_tuning(
      contact_force_n=args.contact_force,
      motion_direction_in_base=args.direction,
      deadband_force_xyz=args.deadband_force,
      excessive_force_threshold_n=args.max_force,
      virtual_translational_inertia_kg=args.virtual_mass,
      virtual_rotational_inertia_kgm2=args.virtual_rot_inertia,
      physical_payload_mass_kg=args.payload_mass,
      contact_stiffness_n_per_m=args.contact_stiffness,
      translational_nullspace_stiffness=args.nullspace_trans_stiffness,
      rotational_nullspace_stiffness=args.nullspace_rot_stiffness,
      max_translational_velocity_mps=args.max_speed,
  )
  print(json.dumps(report.to_dict(), indent=2))
  if args.emit_textproto:
    print("\n# --- HalForceTorqueSensorPart snippet for icon_config.textproto ---")
    print(
        render_hal_ft_part_textproto(
            module_name=args.module_name,
            excessive_force_threshold=args.max_force,
            excessive_torque_threshold=args.max_torque,
            virtual_translational_inertia=args.virtual_mass,
            virtual_rotational_inertia=args.virtual_rot_inertia,
            deadband_force=args.deadband_force,
            deadband_torque=args.deadband_torque,
        )
    )
  return 0


if __name__ == "__main__":
  sys.exit(main())
