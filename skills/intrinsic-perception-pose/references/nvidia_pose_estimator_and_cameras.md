# `nvidia_pose_estimator` & `CameraService` Deep Reference

## 1. Building & Deploying `nvidia_pose_estimator` Model `DataAssets`

Package path in `@intrinsic-core`:
`PKG=@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator`

1. **Export gated Meta SAM 3 ONNX weights once on host** (requires accepting Meta SAM License on `huggingface.co/facebook/sam3` and `hf auth login`):
   ```bash
   bazel fetch ${PKG}:sam3_model_data_asset
   "$(bazel info output_base)/external/intrinsic-core+/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/scripts/prepare_sam3_models.sh" \
     --output-dir "${HOME}/.cache/intrinsic/nvidia_pose_estimator_models"
   ```
   Produces 5 artifacts (`sam3_vision_encoder.onnx`, `sam3_text_encoder.onnx`, `sam3_mask_decoder.onnx`, `sam3_box_decoder.onnx`, and SAM-licensed `bpe_simple_vocab_16e6.txt.gz`).
2. **Build the three `manual`-tagged `DataAsset` bundles**:
   ```bash
   bazel build \
     --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR="${HOME}/.cache/intrinsic/nvidia_pose_estimator_models" \
     --${PKG}:build_full_image=True \
     --${PKG}:download_weights=True \
     ${PKG}:foundationpose_model_data_asset \
     ${PKG}:foundationstereo_model_data_asset \
     ${PKG}:sam3_model_data_asset
   ```
3. **Install onto an active solution & recreate the service instance**:
   ```bash
   inctl asset install --address=localhost:17080 bazel-bin/.../foundationpose_model_data_asset.bundle.tar
   inctl asset install --address=localhost:17080 bazel-bin/.../foundationstereo_model_data_asset.bundle.tar
   inctl asset install --address=localhost:17080 bazel-bin/.../sam3_model_data_asset.bundle.tar

   inctl service delete --address=localhost:17080 nvidia_pose_estimator_service || true
   inctl service add --address=localhost:17080 ai.intrinsic.nvidia_pose_estimator_service
   ```
   > **Important**: TensorRT `.plan` files cached under `/var/lib/file-storage/service_volumes/intrinsic/nvidia_pose_estimator/engine_cache/<hash>/` are tied to the exact GPU compute capability and TensorRT `10.16` version. Never copy `.plan` files across different GPU architectures (`deserialize_cuda_engine` fails without ONNX fallback).

### Per-Request Debug Dumps & PubSub Overlays
- Live overlays publish by default on Zenoh/PubSub topics `ioc_pose_estimator/detections` and `ioc_pose_estimator/poses`.
- Dump per-request `summary.json`, `depth_vis.png`, `sam3_proposals.png`, and `cad_overlay.png` (`[KEPT]` / `[REJ]`) without redeploying by packing a `/tmp/...` path into `PoseEstimationRunConfig.inference_parameters`:
  ```python
  cfg = nvidia_service_config_pb2.NvidiaPoseEstimatorServiceConfig()
  cfg.debug.artifact_dir = "/tmp/pose_debug_dump"
  request.pose_estimation_run_config.inference_parameters.Pack(cfg)
  ```

---

## 2. `CameraService` Routing, Settings & Distortion Pitfalls

- **Envoy Routing Header**: All direct gRPC calls to `intrinsic_proto.perception.v1.CameraService` via `localhost:17080` must attach `x-resource-instance-name: <camera_name>` (`ConnectionParams(address=..., instance_name=camera_name, header="x-resource-instance-name")`), or Envoy returns `Unimplemented`.
- **Uncompressed gRPC Message Size**: Pass `options=[("grpc.max_receive_message_length", -1)]` when calling inline `CameraService/Capture` on high-res RGB-D streams (> 4 MB).
- **GenICam vs. ROS Driver Settings**:
  - **GenICam (`Basler`, `Photoneo`)**: PascalCase SFNC names; `ExposureTime` in **microseconds** (`50000.0` = 50 ms), `ExposureAuto = "Off"`. Disable `AcquisitionFrameRateEnable` before setting `TriggerMode = "On"`.
  - **ROS cameras (`Orbbec Gemini`)**: Lowercase names; `exposure` in **seconds** (`0.001` = 1 ms). Typical Orbbec sensor IDs: `"1"` RGB, `"2"`/`"3"` IR stereo, `"4"` hardware `PIXEL_DEPTH`.
- **Write-Only `ICommand` Settings (`TriggerSoftware`)**:
  `Camera.update_camera_setting` performs a read-before-write (`ReadCameraSetting`), which fails on `Mode.WRITE` registers. Call `CameraClient.update_camera_setting` directly:
  ```python
  from google.protobuf import empty_pb2
  from intrinsic.perception.proto.v1 import camera_settings_pb2

  camera_client.update_camera_setting(
      camera_settings_pb2.CameraSetting(
          name="TriggerSoftware", command_value=empty_pb2.Empty()
      )
  )
  ```
- **OpenCV Thin-Prism Distortion Order Reversal (`s4..s1` vs `s1..s4`)**:
  `_camera_utils.extract_distortion_params` returns `[k1, k2, p1, p2, k3, k4, k5, k6, s4, s3, s2, s1, ...]`. When passing 12- or 14-parameter distortion vectors to `cv2.undistort` or `cv2.projectPoints`, construct explicitly from `DistortionParams` fields in standard OpenCV order (`s1, s2, s3, s4, tx, ty`).
- **Dimensions Column-Major Field Order & `target_t_mesh` Fortran Order**:
  - `intrinsic_proto.perception.v1.Dimensions` has `cols` (width, field 1) and `rows` (height, field 2) -> NumPy `(rows, cols, C)`.
  - In `TrainService/CreateTrainingJob`, `PoseRange` distances are in **meters**, `LatitudeLongitudeViewSpace` angles are in **degrees**, `Symmetry` `AxisAngle.angle` is in **radians**, and `Target.mesh.target_t_mesh.linear.values` is 3x3 **column-major (`order="F"`)**.
