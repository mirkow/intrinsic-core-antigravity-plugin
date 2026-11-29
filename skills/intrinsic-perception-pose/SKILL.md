---
name: intrinsic-perception-pose
description: >-
  Configures and integrates 3D cameras, 6-DoF object pose estimation, and
  dynamic contact/grasp frame synthesis on Intrinsic Core using CameraService,
  nvidia_pose_estimator (SAM 3, FoundationStereo, FoundationPose),
  ioc_train_service, capture_images, estimate_pose, estimate_pose_multi_view,
  and in-hand pose refinement. Use whenever acquiring camera images, registering
  or running 6-DoF pose estimators, debugging GPU/KVStore perception pipelines,
  or converting perceived poses into ObjectWorld frames for manipulation or
  force-controlled contact. Don't use for non-Intrinsic computer vision tasks.
---

# Intrinsic Core 3D Perception & 6-DoF Pose Estimation

Compose this skill with [`intrinsic-camera-calibration`](../intrinsic-camera-calibration/SKILL.md) (so `root_t_camera` is accurate to `< 1 mm` before contact!), [`dynamic_contact_frames.py`](scripts/dynamic_contact_frames.py), and [`intrinsic-visuoforce-bt`](../intrinsic-visuoforce-bt/SKILL.md). Read [`references/nvidia_pose_estimator_and_cameras.md`](references/nvidia_pose_estimator_and_cameras.md) for full `nvidia_pose_estimator` build/deploy commands, GPU memory sizing, camera register rules, and OpenCV distortion pitfalls.

## 1. Deploy & Register 6-DoF Pose Estimators (`nvidia_pose_estimator`)

Intrinsic Core's `nvidia_pose_estimator_service` (`PoseEstimationService` over pure TensorRT 10.16) chains **SAM 3** (open-vocabulary text/box segmentation) -> **FoundationStereo** (optional stereo depth) -> **FoundationPose** (CAD-based 6-DoF pose estimation & refinement):

1. **DataAssets before service creation**: Install `foundationpose_model_data_asset`, `foundationstereo_model_data_asset`, and `sam3_model_data_asset` (`inctl asset install ... --address=localhost:17080`) **after** deploying the solution and **before** `inctl service add ai.intrinsic.nvidia_pose_estimator_service` (if reinstalled later, `inctl service delete nvidia_pose_estimator_service && inctl service add ...` so asset IDs re-bind).
2. **Choose `depth_source` for GPU VRAM**:
   - `DEPTH_SOURCE_HARDWARE` (default, **16 GB VRAM**): Uses `PIXEL_DEPTH` stream (e.g., Orbbec sensor `"4"`) reprojected into detection RGB sensor `"1"`.
   - `DEPTH_SOURCE_STEREO` / `DEPTH_SOURCE_AUTO` (**24 GB VRAM**): Loads FoundationStereo over IR stereo sensors (`"2"`, `"3"`). Note `AUTO` loads FoundationStereo at startup even when hardware depth is present.
3. **Register workpiece `PerceptionModel` DataAsset**:
   ```bash
   bazel run -c opt @intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service/tools:register_using_ioc_train_service -- \
     --address="localhost:17080" \
     --scene_object_id="ai.intrinsic.my_workpiece" \
     --pose_estimator_id="ai.intrinsic.my_workpiece_estimator" \
     --refinement_iters=5 --confidence_threshold=0.2 --visibility_threshold=0.2 \
     --text_prompt="metallic bracket"
   ```
   - **Hot-patching thresholds**: After updating an installed `PerceptionModel` DataAsset (`UPDATE_POLICY_UPDATE_COMPATIBLE`), immediately call `PoseEstimationService/DeletePoseEstimation(asset_id)` to evict the server's in-memory parameter cache.
   - **Short-lived client scripts**: Always set `cleanup_model_on_destruction = false` so exiting client scope does not unload GPU weights (which causes a 60+ second reload spike on the next call).

## 2. Select the SBL Perception Skill Pattern

- **Single-View RGB-D Capture + Pose Estimation (`capture_images` -> `estimate_pose` / `estimate_pose_multi_view`)**:
  - Move arm to an unoccluded `view` frame (or close gripper fingers to clear the camera FOV) and wait for `"intrinsic.is_settled"`.
  - Ensure the `CaptureResult` contains **both** `1` `PIXEL_INTENSITY` image and `1` `PIXEL_DEPTH` `float32` meter map (`sensor_ids=[1, 4]` on Orbbec).
  - Pass `[capture_action.result.capture_data]` and `PoseEstimatorId(package="ai.intrinsic", id="<estimator>")` into `estimate_pose_multi_view` (capping simultaneous views at **`<= 4`** with wide angular baselines to avoid $O(B^K)$ tensor blowup; populate all 4 `camera_1..4` equipment slots when required by SDK wrappers, repeating the handle for `< 4` cameras).
- **Direct Digital-Twin Alignment (`ai.intrinsic.estimate_and_update_pose`)**:
  - Automatically applies the highest-confidence pose to the target `SceneObject` in `ObjectWorld`.
- **In-Hand Part Refinement (`TCP` -> Stationary External Camera)** *(critical before tight F/T peg-in-hole or chamfer insertion!)*:
  - When the robot holds a grasped part in front of a fixed external camera across multiple wrist poses, `world_ts_camera` is constant across captures, so standard `MergeResults` collapses camera baselines to identity. Instead, compute relative object transforms via the moving `root_t_tcp` at each settled capture pose and reparent/update `tcp_t_workpiece` in `ObjectWorld` before approaching the insertion fixture.

## 3. Synthesize Safe Standoff & Contact Frames (`dynamic_contact_frames.py`)

Never feed raw noisy vision Z directly into a stiff rigid move when a wrist F/T sensor is available:
1. Transform `cam_t_target` into `root_t_target = root_t_camera * cam_t_target` (using the camera's optical `sensor` frame node in `ObjectWorld`).
2. Enforce `min_safe_z` (aborting before motion if a bad depth outlier places the target inside the table!).
3. Resolve discrete rotational symmetry ($C_2$ cuboid / $C_n$ bolt pattern) by picking the candidate quaternion maximizing $|\langle q_{\text{cand}}, q_{\text{tool}}\rangle|$ to prevent $180^\circ$ / $2\pi$ wrist flips.
4. Publish a **free-space `pre_contact` standoff frame** (`1–5 cm` back along the approach axis, where `ActionId.TARE` runs unloaded) and a **nominal `contact` frame**, handing off final surface/datum localization to `move_to_contact` (`intrinsic-ft-control`). Use [`dynamic_contact_frames.py`](scripts/dynamic_contact_frames.py) inside `bt.PythonScript` or custom skills.

## 4. Prevent Zenoh KVStore Memory Leaks & GigE Drops

- Multi-waypoint captures (`ai.intrinsic.capture_images`) write multi-MB buffers to Zenoh KVStore (`capture_results/<UUID>`). Supply distinct `StorageLocation(store="kv_store", key=f"wp_{i}")` per waypoint so captures do not overwrite one another, and **delete consumed keys inside `try...finally`** so `zenoh-router` never OOM-restarts (which drops `/tf` and triggers `Frame [root] does not exist`).
- On GigE Vision cameras (`Aravis`), attach `x-resource-instance-name: <camera_name>` on port `17080`, stop active streams before mutating `AcquisitionMode`, set `ExposureAuto = "Off"` before manual `ExposureTime` (microseconds on GenICam vs. seconds on ROS drivers), and enable `9000` MTU Jumbo Frames + `BayerRG8` for multi-camera cells.

## Verification Checklist

- [ ] `nvidia_pose_estimator` DataAssets installed prior to `inctl service add`; warmup complete (`[Warmup Resident]`).
- [ ] `CaptureResult` verified to carry 1 intensity + 1 meter-scale float32 depth image (`<= 4` views in multi-view).
- [ ] `min_safe_z` gate and symmetry-aware closest-quaternion selection applied via `dynamic_contact_frames.py`.
- [ ] Standoff frame separates collision-checked free-space approach from unloaded F/T taring and compliant touchdown.
- [ ] Consumed `capture_results/*` KVStore keys evicted in `try...finally`.
