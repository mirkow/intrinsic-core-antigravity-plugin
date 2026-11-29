---
name: intrinsic-architecture-standards
trigger: model_decision
description: >-
  Architectural invariants, hermetic Bazel Bzlmod conventions, Protobuf typing,
  Envoy ingress routing, and spatial/matrix math rules for Intrinsic Core
  repositories and solutions. Use when authoring, refactoring, building, or
  debugging Intrinsic Core skills, services, SBL Behavior Trees, or world
  configurations. Don't use for non-Intrinsic projects.
---

# Intrinsic Core Architecture & SDK Standards

Adhere to these platform invariants whenever writing or modifying Intrinsic Core code:

1. **Strictly Stateless Skills vs. Persistent Services**
   - The Skill runtime instantiates a **fresh `skill_interface.Skill` object on every call** (`get_footprint()`, `preview()`, `execute()`). Never store mutable cross-tick state on `self.*`, open persistent sockets, or load ML weights in `__init__()`.
   - Offload GPU models, continuous sensor streams, and stateful tracking to a persistent containerized **`intrinsic_service`** asset, and keep custom skills as thin stateless gRPC clients.
   - Compose multi-step behaviors in Behavior Trees (`intrinsic.solutions.behavior_tree`) rather than calling skills from inside another skill.

2. **Hermetic Bazel 8+ Bzlmod & Strongly-Typed Protobuf Contracts**
   - Manage all dependencies hermetically in `MODULE.bazel` (`@ai_intrinsic_sdks`, `@rules_python` Python 3.11 toolchain, `requirements.in` -> `bazel run //:requirements.update`). Run code and tests via `bazel run` and `bazel test //tests/...` (or `--build_tests_only` to avoid building multi-GB container layers); never invoke unmanaged host `python3`, scrape wheel caches, set `PYTHONPATH` to system site-packages, or create mock `intrinsic/` packages.
   - Declare all Skill and Service inputs/outputs in `.proto` schemas (marking scalar `bool`/`int`/`double` fields `optional` when `false`/`0` must be distinguishable from unset). Serialize service configs to binary `google.protobuf.Any` (`.binpb`) for `inctl service add --config=...` (never `.textproto`).

3. **Local Cluster Gateway & Envoy Instance Routing**
   - Connect CLI and SBL scripts to `--address=localhost:17080` (omit `org`/`project`/`cluster` on local workcells; create one `deployments.Solution` per thread).
   - Attach metadata header `x-resource-instance-name: <instance_name>` when calling deployed asset gRPC services (`CameraService`, `GPIOService`, `IconApi`) through port `17080`, and always pass `--instance_name=icon` to `inctl icon ...` (omitting it returns `Unimplemented`).
   - Iterate `solution.resources` via `dir(solution.resources)` (never `for r in solution.resources:` or `len(solution.resources)`), wrap actions inside `bt.Fallback.Try(node=bt.Task(...))`, and pass `start_from_world_state=worlds.EditWorldId.BELIEF` to `executive.run()` after mutating `solution.world`.

4. **SI Units, Quaternions, `Matrix6d`, & `CartesianLimits` Hygiene**
   - **Meters everywhere**: CAD collision/visual meshes and `CharucoPattern` (`square_length`, `marker_length`, with `0 < marker_length < square_length`) must be in **meters**—millimeter meshes inflate volumes `1e9x` (`Large volume mesh detected`) and stall motion planning.
   - **Poses & Native Floats**: Construct `Pose3(rotation=..., translation=[x, y, z])` with keyword arguments and native Python `float` lists/tuples (not raw `np.ndarray`). `icon.Transform` requires unit quaternions normalized within `1e-12`; `CartState.pose` requires `[x, y, z, qx, qy, qz, qw]` (7 elements). Compare orientations via `Pose3` / `Rotation3` (antipodal `+q`/`-q` invariant).
   - **6x6 Matrices & Limits**: Validate `matrix.shape == (6, 6)` before calling `matrix_conversions.from_ndarray` (`Matrix6d.data` takes 36 row-major doubles; note `from_ndarray`'s chained `!=` guard does not catch non-6x6 square matrices). In `CartesianLimits`, all `min_translational_{velocity,acceleration,jerk}` elements must be `<= 0.0`, all `max_translational_*` `>= 0.0` (length 3 each), and rotational limits `>= 0.0`.
