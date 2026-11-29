# Camera Calibration Diagnostics & `ObjectWorldUpdates` Persistence

## 1. Persisting `"init_world"` Extrinsics to `.updates.pbtxt`

`CalibrationService/Save` (and `ai.intrinsic.save_calibration_result`) writes calibrated camera transforms to `"init_world"` in cluster memory, which is wiped on `inctl solution stop` or `bazel run //:my_solution`. Always serialize the calibrated transform to your repository's `.updates.pbtxt` file:

```python
from google.protobuf import text_format
from intrinsic.math.python import proto_conversion
from intrinsic.solutions import deployments
from intrinsic.world.proto import object_world_service_pb2, object_world_updates_pb2


def export_camera_extrinsics_pbtxt(
    address: str,
    camera_object_name: str,
    output_pbtxt_path: str,
) -> None:
  """Reads calibrated parent_t_camera from belief world and writes ObjectWorldUpdates."""
  solution = deployments.connect(address=address)
  world = solution.world
  cam_obj = getattr(world, camera_object_name)
  parent_obj = cam_obj.parent

  parent_t_cam = world.get_transform(parent_obj, cam_obj)
  updates = object_world_updates_pb2.ObjectWorldUpdates(
      updates=[
          object_world_updates_pb2.ObjectWorldUpdate(
              update_transform=object_world_service_pb2.UpdateTransformRequest(
                  node_a=parent_obj.transform_node_reference,
                  node_b=cam_obj.transform_node_reference,
                  a_t_b=proto_conversion.pose_to_proto(parent_t_cam),
                  node_to_update=cam_obj.transform_node_reference,
              )
          )
      ]
  )
  with open(output_pbtxt_path, "w", encoding="utf-8") as f:
    f.write(text_format.MessageToString(updates))
```

---

## 2. Calibration Symptom-to-Fix Decision Tree

| Symptom / Error | Root Cause | Fix |
| :--- | :--- | :--- |
| `Calibrate` produces camera 100–1000 m away from robot | `CharucoPattern` `square_length` / `marker_length` entered in millimeters (`20.0`) instead of meters (`0.020`) | Divide dimensions by `1000.0` (strictly meters, `0 < marker_length < square_length`). |
| `FAILED_PRECONDITION: Intrinsic calibration of multi-sensor cameras is not supported` | `calibrate_intrinsics = true` on RGB-D camera (`sensors().size() > 1`) | Set `calibrate_intrinsics = false`; use factory intrinsics and solve extrinsics only. |
| `FAILED_PRECONDITION: PoseEstimationConfig (v1) target is not a Charuco pattern` | Non-ChArUco `PoseEstimatorId` passed to `initialize_calibration` | Supply explicit `pattern_detection_config` with a `CharucoPattern` or a ChArUco estimator asset. |
| `CAPTURE_DATA_STATUS_INSUFFICIENT_MARKER_POINTS` | `< 10` non-collinear ChArUco corners detected due to glare, motion blur, or steep tilt | Wait on `"intrinsic.is_settled"` before capture, reduce tilt angle, and tune exposure (`ExposureAuto = "Off"`). |
| `CaptureData` fails after 100 captures (`FAILED_PRECONDITION`) | Hit `kMaxCalibrationDataPoints = 100` session cap | Prune bad frames via `DeleteCapture(capture_id)` or call `Initialize` to reset session. |
| `CaptureData` fails with `INVALID_ARGUMENT` on `base_t_flange` | Explicit `base_t_flange` differs from `ObjectWorld` by `> 1e-4` when `arm_part` was initialized | Omit `base_t_flange` from `CaptureDataRequest` so `CalibrationService` reads `ObjectWorld` directly. |
| `collect_calibration_data` collects `< 3` poses without failing | Planner silently skipped unreachable waypoint transitions | Shrink `sample_box_halfsize` or use `pre_calibration_params` around a known unobstructed view pose. |
