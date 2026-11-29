# Canonical `@ai_intrinsic_sdks` Bazel Targets & Proto Imports

## 1. Frequently Used Python & Proto Bazel Targets

| Domain | Bazel Dependency Target (`deps = [...]`) | Python Import Path |
| :--- | :--- | :--- |
| **Skill Interface & Footprint** | `@ai_intrinsic_sdks//intrinsic/skills/python:skill_interface`<br>`@ai_intrinsic_sdks//intrinsic/skills/proto:footprint_py_pb2` | `from intrinsic.skills.python import skill_interface`<br>`from intrinsic.skills.proto import footprint_pb2` |
| **ICON Python Client & Equipment** | `@ai_intrinsic_sdks//intrinsic/icon/python:icon_api`<br>`@ai_intrinsic_sdks//intrinsic/icon/python:cancelation`<br>`@ai_intrinsic_sdks//intrinsic/icon/equipment:equipment_utils`<br>`@ai_intrinsic_sdks//intrinsic/icon/equipment:force_control_settings_py_pb2` | `from intrinsic.icon.python import icon_api, cancelation`<br>`from intrinsic.icon.equipment import equipment_utils`<br>`from intrinsic.icon.equipment import force_control_settings_pb2` |
| **ICON Force & Admittance Actions** | `@ai_intrinsic_sdks//intrinsic/icon/actions:force_primitive_utils`<br>`@ai_intrinsic_sdks//intrinsic/icon/actions:cartesian_admittance_utils`<br>`@ai_intrinsic_sdks//intrinsic/icon/actions:tare_force_torque_sensor_utils`<br>`@ai_intrinsic_sdks//intrinsic/icon/actions:stop_utils`<br>`@ai_intrinsic_sdks//intrinsic/manipulation/skills/force:utils`<br>`@ai_intrinsic_sdks//intrinsic/manipulation/skills/force:contact_stiffness_py_pb2` | `from intrinsic.icon.actions import force_primitive_utils`<br>`from intrinsic.icon.actions import cartesian_admittance_utils`<br>`from intrinsic.icon.actions import tare_force_torque_sensor_utils`<br>`from intrinsic.icon.actions import stop_utils`<br>`from intrinsic.manipulation.skills.force import utils, contact_stiffness_pb2` |
| **ObjectWorld & Collision Settings** | `@ai_intrinsic_sdks//intrinsic/world/python:object_world_client`<br>`@ai_intrinsic_sdks//intrinsic/world/proto:object_world_service_py_pb2_grpc`<br>`@ai_intrinsic_sdks//intrinsic/world/proto:object_world_refs_py_pb2`<br>`@ai_intrinsic_sdks//intrinsic/world/proto:collision_settings_py_pb2` | `from intrinsic.world.python import object_world_client`<br>`from intrinsic.world.proto import object_world_service_pb2_grpc`<br>`from intrinsic.world.proto import object_world_refs_pb2, collision_settings_pb2` |
| **Motion Planning** | `@ai_intrinsic_sdks//intrinsic/motion_planning:motion_planner_client`<br>`@ai_intrinsic_sdks//intrinsic/motion_planning/proto/v1:motion_planner_service_py_pb2_grpc`<br>`@ai_intrinsic_sdks//intrinsic/motion_planning/proto/v1:geometric_constraints_py_pb2` | `from intrinsic.motion_planning import motion_planner_client`<br>`from intrinsic.motion_planning.proto.v1 import motion_planner_service_pb2_grpc`<br>`from intrinsic.motion_planning.proto.v1 import geometric_constraints_pb2` |
| **Perception & Pose Estimation** | `@ai_intrinsic_sdks//intrinsic/perception/proto/v1:camera_service_py_pb2_grpc`<br>`@ai_intrinsic_sdks//intrinsic/perception/proto/v1:pose_estimation_service_py_pb2_grpc`<br>`@ai_intrinsic_sdks//intrinsic/perception/proto/v1:pose_estimator_id_py_pb2` | `from intrinsic.perception.proto.v1 import camera_service_pb2_grpc`<br>`from intrinsic.perception.proto.v1 import pose_estimation_service_pb2_grpc`<br>`from intrinsic.perception.proto.v1 import pose_estimator_id_pb2` |
| **Math (`Pose3`, `Rotation3`, Conversions)** | `@ai_intrinsic_sdks//intrinsic/math/python:data_types`<br>`@ai_intrinsic_sdks//intrinsic/math/python:proto_conversion` | `from intrinsic.math.python import data_types, proto_conversion` |
| **Solution Building Library (SBL)** | `@ai_intrinsic_sdks//intrinsic/solutions:deployments`<br>`@ai_intrinsic_sdks//intrinsic/solutions:behavior_tree` | `from intrinsic.solutions import deployments, behavior_tree as bt, worlds` |

---

## 2. Serializing Service Configs to Binary `.binpb` (`google.protobuf.Any`)

`inctl service add --config=...` requires a binary-serialized `google.protobuf.Any` message:

```python
from google.protobuf import any_pb2
from my_org.proto import my_service_config_pb2

cfg = my_service_config_pb2.MyServiceConfig(poll_rate_hz=100.0)
packed = any_pb2.Any()
packed.Pack(cfg)
with open("my_service_config.binpb", "wb") as f:
  f.write(packed.SerializeToString())
```
