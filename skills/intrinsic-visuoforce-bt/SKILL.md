---
name: intrinsic-visuoforce-bt
description: >-
  Composes end-to-end Intrinsic Core Behavior Trees using the Solution Building
  Library (intrinsic.solutions) that fuse 3D perception, collision-checked
  motion planning (move_robot), and force-torque compliant contact
  (move_to_contact, seating, insertion, retract). Use when building, modifying,
  or orchestrating SBL applications (such as machine tending, assembly, kitting,
  surface probing, or peg-in-hole insertion) combining cameras and force-torque
  control. Don't use for low-level C++ HAL drivers or non-Intrinsic frameworks.
---

# Composing Visuoforce Behavior Trees with `intrinsic.solutions` (SBL)

Combine [`intrinsic-perception-pose`](../intrinsic-perception-pose/SKILL.md), [`intrinsic-ft-control`](../intrinsic-ft-control/SKILL.md), and reusable builders in [`visuoforce_bt_patterns.py`](scripts/visuoforce_bt_patterns.py). Read [`references/sbl_bt_motion_and_cel.md`](references/sbl_bt_motion_and_cel.md) for SBL connection rules, `move_robot` geometric constraints, CEL/blackboard wiring, and `$2\pi$` wrist-flip prevention.

## 1. Canonical 6-Phase Visuoforce Subtree Architecture

Structure every perception-to-force-contact operation (infeed pick, vise seating, peg-in-hole insertion, or compliant placement) as an explicit, recoverable `bt.Sequence`:

1. **Pre-Position Fixtures & Clear FOV**: Actuate doors/clamps/vises **before** robot motion to avoid `lock_the_universe` resource contention; move arm (`ANY`) to `view` frame and close/retract gripper fingers if they occlude the camera.
2. **Acquire & Localize (`bt.Retry`, `max_tries=3`)**: Run `capture_images` -> `estimate_pose_multi_view` -> `bt.PythonScript` ([`dynamic_contact_frames.py`](../intrinsic-perception-pose/scripts/dynamic_contact_frames.py)) to update `root_t_target`, enforce `min_safe_z`, pick the closest symmetry yaw, and publish `pre_contact` (standoff) and `contact` frames.
3. **Collision-Checked Free-Space Move to Standoff**: Open/prepare gripper and call `ai.intrinsic.move_robot` to reach `pre_contact` (`ANY` to hover, `LINEAR` into final `1–5 cm` standoff) with `skip_fuzzy_cache_check=True` on dynamic frames and `ensure_same_branch=True` prior to linear segments.
4. **Resilient Compliant Touchdown / Seating (`bt.Fallback` + `bt.Retry`)**:
   - Exclude expected contact collision pairs (`(tool_object_name, workpiece_name)` and/or `(workpiece_name, fixture_name)`) via scoped `CollisionSettings`.
   - **Primary branch (`bt.Retry`, `max_tries=2`)**: Execute `ai.intrinsic.move_to_contact` along tool `+Z` (`5–15 N` typical). Set `recovery=` to a **`LINEAR` move back to the unloaded `pre_contact` standoff** so if an attempt fails (e.g., Gazebo `ActionId.STABILIZE` timeout `10301`), the next `ActionId.TARE` runs in free space—**never re-tare in contact**.
   - **Optional simulation fallback (`bt.Fallback`)**: Only in pure Gazebo simulation where rigid-body contact restitution causes repeated `10301` timeouts, optionally attach a guarded `LINEAR` seat fallback to `contact`; keep `fallback_task=None` on physical hardware so missed contacts fail safely rather than driving stiffly.
5. **Post-Contact Settle, Actuate & Belief World Sync**:
   - Optional micro-retract (`e.g. -2 to -3 cm` along tool `-Z` via `RelativePoseEquality`) if jaw fingertips bottomed out on the top face and need side-wall clearance, OR hold seating force while closing vise/clamp.
   - Actuate gripper/clamp and immediately call `ai.intrinsic.attach_object_to_robot` (on grasp) or `ai.intrinsic.detach_object` (on release) so `ObjectWorld` collision geometry tracks physical coupling.
6. **Guarded Linear Retract**: Retract linearly (`LINEAR` `RelativePoseEquality` along tool `-Z` or `move_robot` to `pre_contact`) keeping initial departure contact pairs excluded so sensed joint noise at contact never triggers `Segment 0: Invalid initial joint configuration... collision(s) detected`.

## 2. Critical SBL & Executive Guardrails

- **Connection & World Sync**: Connect via `deployments.connect(address="localhost:17080")` (never pass `org` with `address`; one `Solution` per thread). Pass `start_from_world_state=worlds.EditWorldId.BELIEF` to `solution.executive.run(tree, ...)` whenever prior Python edits to `solution.world` must propagate to Gazebo (`sim_world`).
- **Simulation Mode vs. Operation Mode**: When the cluster runs in `--operation_mode=sim` (Gazebo), keep the SBL Executive in `reality` mode (default) so skills execute against Gazebo and simulated cameras/F/T sensors; use `preview` / `fast_preview` only for kinematic belief-world dry runs.
- **Explicit `bt.Task` Wrapping & Resource Iteration**: Always wrap skill calls in `bt.Task(action=...)` inside `bt.Fallback.Try(node=...)` and `bt.Selector.Branch(node=...)`, and iterate `solution.resources` via `dir(solution.resources)` (never `len()` or `for r in solution.resources:`).

## Verification Checklist

- [ ] Dynamic frames updated in `ObjectWorld` with `min_safe_z` and closest-symmetry quaternion before motion.
- [ ] `move_to_contact` wrapped in `bt.Retry` whose `recovery` returns linearly to unloaded `pre_contact` standoff before re-taring.
- [ ] Physical hardware runs disable stiff `LINEAR` contact fallbacks (`fallback_task=None`).
- [ ] Scoped `CollisionSettings` exclude `(tool, workpiece)` / `(workpiece, fixture)` on both contact approach and initial linear retreat.
- [ ] `attach_object_to_robot` / `detach_object` paired with every physical grasp/release.
