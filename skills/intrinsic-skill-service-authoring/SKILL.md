---
name: intrinsic-skill-service-authoring
description: >-
  Scaffolds, authors, tests, and packages custom stateless Intrinsic Core skills
  (skill_interface.Skill) and persistent gRPC services (intrinsic_service) in a
  hermetic Bazel 8+ Bzlmod workspace, especially custom force-torque skills
  (spiral search, chamfer insertion, surface following) and stateful perception
  inference services. Use whenever creating new custom skills, services, Protobuf
  schemas, manifests, MODULE.bazel / BUILD rules, or py_test suites for
  Intrinsic Core. Don't use for composing existing skills in SBL Behavior Trees
  (use intrinsic-visuoforce-bt).
---

# Authoring Custom Intrinsic Core Skills & Services in Bazel

Follow [`intrinsic_architecture_standards.md`](../../rules/intrinsic_architecture_standards.md) and [`references/bazel_sdk_targets_and_protos.md`](references/bazel_sdk_targets_and_protos.md). Before authoring from scratch, inspect existing cluster capabilities (`inctl asset list --address=localhost:17080`) so built-in primitives (`move_robot`, `move_to_contact`, `estimate_pose_multi_view`) are reused whenever sufficient.

## 1. Split Stateless Leaf Skills vs. Persistent Services

- **Custom Force-Torque / Motion Skill (`skill_interface.Skill`)**:
  - Scaffold via `inctl skill create com.my_org.chamfer_insert --proto_package=com.my_org`.
  - **Stateless contract**: A fresh instance is created on every `get_footprint()`, `preview()`, and `execute()` call. Never store cross-tick state on `self.*` or load models in `__init__()`.
  - **`required_equipment(cls)` & Manifest**: Declare equipment slots (`{"robot": "robot_arm"}` requiring `IconApi`, `Icon2PositionPart`, `Icon2ForceTorqueSensorPart` in `.manifest.textproto`) and set `supports_cancellation: true`.
  - **`get_footprint()`**: Reserve `ObjectWorldReservation(type=WRITE, object=robot_node.reference.by_name)` (or `lock_the_universe=True` when full collision isolation is required).
  - **`preview()`**: `PreviewContext` has **no physical `resource_handles`**—resolve kinematic objects via `context.get_kinematic_object_for_equipment("robot")` and emit speculative scene updates via `context.record_world_update(update, elapsed, duration)`.
  - **`execute()`**: Call `context.canceller.ready()`, unpack `ForceControlParams.from_resource_handle(handle)`, run real-time ICON actions inside `with icon_client.start_session(...)` via `IconSkillCanceller` ([`intrinsic-ft-control`](../intrinsic-ft-control/SKILL.md)), and raise `SkillCancelledError` when cancelled.
- **Persistent Vision / Tracking Service (`intrinsic_service`)**:
  - Scaffold via `inctl service create com.my_org.tactile_vision_tracker`.
  - Load TensorRT/ONNX weights, camera subscriptions, or tactile/wrench ring buffers **once** at container startup and expose strongly-typed gRPC RPCs.
  - Connect from your thin stateless skill using `context.resource_handles["tracker"].connection_info.grpc` with header `x-resource-instance-name: <instance_name>`.

## 2. Hermetic Bazel 8+ Bzlmod & Protobuf Hygiene

1. Initialize standalone workspaces with `inctl bazel init`, configure Python `3.11` via `rules_python` (`pip.parse` + `bazel run //:requirements.update`), and keep clean local `.bazelrc` flags (`common -c opt`, `common --remote_upload_local_results=false`).
2. Mark scalar `bool`/`int32`/`double` fields `optional` in `.proto` schemas whenever `false` or `0.0` (e.g., `force: 0.0` for zero-force compliance!) must be distinguished from unset defaults.
3. Verify offline with hermetic `py_test` (`bazel test //tests/...` or `bazel test --build_tests_only //...` to skip multi-GB container layers).

## 3. Deploy & Sideload to the Local Cluster (`localhost:17080`)

- **Skills (1-step)**: `inctl skill install bazel-bin/.../my_skill.bundle.tar --address=localhost:17080` and verify with `inctl skill list --address=localhost:17080`.
- **Services (2-step class -> instance)**:
  1. Register class: `inctl asset install bazel-bin/.../my_service.bundle.tar --address=localhost:17080`
  2. Instantiate with binary `google.protobuf.Any` `.binpb` config (never `.textproto`):
     `inctl service add com.my_org.my_service --name=my_instance --config=cfg.binpb --address=localhost:17080`
- **Containerd socket circuit breaker**: If `inctl asset/skill install` fails `<= 2` times with `connect: connection refused` on `/run/containerd/containerd.sock` or `localhost:17127` inside a client sandbox, stop cluster upload retries immediately and verify hermetically via `bazel build` and `bazel test`.

## Verification Checklist

- [ ] Skill class is strictly stateless (`no self.*` cross-tick mutations, no heavy `__init__`).
- [ ] `.proto` uses `optional` for zero-meaningful scalars (`0.0 N`, `false`); `.binpb` used for `inctl service add --config`.
- [ ] `preview()` avoids `context.resource_handles`; `execute()` wires `context.canceller` / `IconSkillCanceller`.
- [ ] Hermetic `bazel test` passes without host `PYTHONPATH` or network access.
