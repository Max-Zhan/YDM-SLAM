# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

YDM-SLAM (YOLOv8-ORBSLAM) is a dynamic SLAM system that extends ORB-SLAM3 with deep learning-based dynamic object detection and removal. It combines:
- **ORB-SLAM3**: Visual SLAM for camera pose estimation and mapping
- **YOLOv8**: Instance segmentation for semantic object detection
- **FlowNet**: Optical flow estimation for motion-based dynamic detection
- **Dynamic Probability Framework**: Probabilistic fusion of semantic, motion, and geometric cues
- **ROS Integration**: Real-time point cloud publishing for navigation and mapping

The system is designed for RGB-D SLAM in dynamic environments (e.g., warehouses with people and moving objects), producing clean static maps by filtering out dynamic content.

## Build Commands

### Initial Build
```bash
./build.sh
```
Builds third-party libraries (DBoW2, g2o, Sophus), extracts ORB vocabulary, and compiles core targets (`rgbd_tum`, `flow_infer`).

### Incremental Build (Skip Third-Party)
```bash
./build.sh rgbd
# or
YDM_SKIP_THIRDPARTY=1 ./build.sh
```

### Build with ROS Support
```bash
YDM_WITH_ROS=1 ./build.sh
cd ros_ws && catkin_make
```
Enables ROS1 publishing (`rgbd_ros` target) and builds the ROS workspace for OctoMap/navigation integration.

### Skip Vocabulary Extraction
```bash
YDM_SKIP_VOCAB=1 ./build.sh
```

## Running the System

### Dataset Demos

**Static Environment (TUM RGB-D)**:
```bash
./run_static.sh
```

**Dynamic Environment (TUM RGB-D with people)**:
```bash
./run_dynamic.sh
```
Enables YOLO detection, FlowNet optical flow, and dynamic probability filtering. Publishes point clouds to ROS if `YDM_ROS=1`.

### Gazebo Simulation with TurtleBot

**Launch Gazebo** (separate terminal):
```bash
roslaunch turtlebot3_gazebo turtlebot3_world.launch
```

**Run YDM-SLAM + OctoMap + Navigation**:
```bash
./run_gazebo_turtlebot.sh
```
Starts SLAM, OctoMap server, move_base navigation, and keyboard teleop. See `GAZEBO_TURTLEBOT_GUIDE.md` for details.

### ROS Visualization Only
```bash
./run_ros.sh
```
Launches OctoMap server and RViz. Run SLAM separately with `YDM_ROS=1 ./run_dynamic.sh`.

## Key Environment Variables

All configuration is done via `YDM_*` environment variables (no config file editing needed):

### Core Toggles
- `YDM_ROS=1`: Enable ROS publishing (point clouds, TF transforms)
- `YDM_WITH_ROS=1`: Build with ROS support (compile-time flag)
- `YDM_VIEW_DEBUG=1`: Enable Pangolin debug visualization windows

### YOLO Configuration
- `YDM_YOLO_MODEL_PATH`: Path to YOLOv8 ONNX model (default: `models/yolo11s-seg.onnx`)
- `YDM_YOLO_CONF_TH=0.5`: Detection confidence threshold
- `YDM_YOLO_NMS_TH=0.45`: Non-maximum suppression threshold
- `YDM_YOLO_MASK_TH=0.5`: Segmentation mask threshold

### FlowNet Configuration
- `YDM_FLOW_NET_MODEL_PATH`: Path to FlowNet ONNX model (default: `FastFlowNet/export/fastflownet_things3d_dynamic.onnx`)
- `YDM_FLOW_NET_KIND=FASTFLOWNET`: Flow network type
- `YDM_FLOWNET_ASYNC=1`: Run FlowNet asynchronously (parallel with ORB extraction)
- `YDM_RESIDUAL_ITERATIONS=5`: Flow refinement iterations

### Dynamic Probability
- `YDM_DYNPROB_TAU_DROP=0.55`: Threshold for marking features as dynamic (higher = more aggressive filtering)
- `YDM_OBS_STRIDE=2`: Compute dynamic probability every N frames (lower = more frequent, higher CPU)
- `YDM_OBS_WARMUP_FRAMES=30`: Skip dynamic detection for first N frames (allow SLAM initialization)
- `YDM_DYN_CULL_MODE=soft`: Culling mode (`soft` = probabilistic weighting, `hard` = binary removal)

### Background Peeling (DIO-SLAM-style)
- `YDM_BG_PEEL=1`: Enable iterative background/foreground separation
- `YDM_BG_PEEL_ITERS=5`: Number of peeling iterations
- `YDM_BG_PEEL_SIGMA_SCALE=6`: Outlier threshold multiplier

### Temporal Smoothing
- `YDM_REF_TEMPORAL=1`: Enable temporal consistency filtering (reduces flickering)
- `YDM_REF_ALPHA_ON=0.40`: EMA weight when object detected
- `YDM_REF_ALPHA_OFF=0.08`: EMA weight when object not detected (slow decay)
- `YDM_FLOW_SMOOTH=1`: Apply exponential smoothing to optical flow

### ROS Coordinate Transforms
- `YDM_ROS_TRANSFORM_MODE=CAMERA_OPTICAL`: Coordinate frame conversion mode
  - `CAMERA_OPTICAL`: Standard OpenCV→ROS (x_ros=z_orb, y_ros=-x_orb, z_ros=-y_orb)
  - `FLIP_Z`: Flip Z axis only
  - `IDENTITY`: No transformation (debug)

### Depth Filtering
- `YDM_PCD_MIN_DEPTH=0.1`: Minimum depth for point cloud generation (meters)
- `YDM_PCD_MAX_DEPTH=5.0`: Maximum depth for point cloud generation (meters)
  - Default 0.1-5.0m matches RealSense D435 specs in Gazebo
  - Adjust based on environment: 3m for close-range, 8m for large spaces

### Performance
- `YDM_PERF_TIMING=1`: Enable detailed timing statistics
- `YDM_PERF_TIMING_WINDOW=10`: Print stats every N frames
- `YDM_PCD_PIXEL_STRIDE=2`: Point cloud downsampling stride (higher = faster, sparser)

### Debugging
- `YDM_DYNPROB_LOG=1`: Log dynamic probability statistics to file
- `YDM_DYNPROB_LOG_PATH=/tmp/ydm_dynprob.log`: Log file path
- `YDM_DEBUG_DYNAMIC=1`: Verbose dynamic detection logging
- `YDM_VIEW_DEBUG_SAVE=1`: Save debug images to disk

## Architecture Overview

### Core SLAM Pipeline (per frame)

1. **GrabImageRGBD()** → Create `Frame` with RGB-D images
2. **YOLO Detection** → Instance segmentation masks + class IDs (Tracking.cc:~600)
3. **ORB Feature Extraction** → Keypoints + descriptors (Frame.cc)
4. **FlowNet (async)** → Optical flow + residual computation (Tracking.cc:5326)
5. **ComputeDynamicProbabilities()** → Fuse semantic + motion + epipolar cues (Tracking.cc:733)
6. **VerifyAndPruneFeatures()** → Mark features with p_dyn > tau_drop as outliers
7. **TrackWithMotionModel()** → Pose estimation (excluding dynamic features)
8. **TrackLocalMap()** → Refine pose with local map points
9. **NeedNewKeyFrame()** → Insert keyframe if needed
10. **PointCloudMapping** → Generate dense RGBA point clouds (separate thread)
11. **RosBridge** → Publish clouds + TF to ROS (if `YDM_ROS=1`)

### Key Components

**System.h/cc** (src/System.cc)
- Main orchestrator: initializes Tracking, LocalMapping, LoopClosing, Viewer threads
- Instantiates YoloDetection and PointCloudMapping modules
- Manages ORB vocabulary and Atlas (KeyFrame database)

**Tracking.h/cc** (src/Tracking.cc)
- Primary tracking pipeline: processes each frame via `Track()` method
- Integrates YOLO, FlowNet, and dynamic probability estimation
- Maintains frame history for optical flow computation
- Key methods:
  - `Track()`: Main entry point (line ~400)
  - `ComputeDynamicProbabilities()`: Probability fusion (line 733)
  - `GlobalFlowDynamicDetection()`: Flow-based detection (line 5326)
  - `VerifyAndPruneFeatures()`: Feature filtering (line 2300)

**Frame.h/cc** (src/Frame.cc, include/Frame.h)
- Per-frame data structure storing:
  - ORB features: `mvKeys`, `mDescriptors`
  - Dynamic masks: `mvDynamicMask`, `mInstanceIdMask`
  - Per-feature probabilities: `mvDynProb`, `mvbDynOutlier`
  - Per-pixel probability map: `mDynProbMap` (optional, for dense mapping)
  - Semantic info: `mvInstanceClassIds`, `mvInstanceScores`, `mvInstanceNames`

**KeyFrame.h/cc** (src/KeyFrame.cc, include/KeyFrame.h)
- Extends Frame with covisibility graph connections
- Stores RGB (`imLeftRgb`) and depth (`imDepth`) for point cloud generation
- Preserves dynamic masks for dense mapping
- Used by LocalMapping and LoopClosing threads

**YoloDetect.h/cpp** (src/YoloDetect.cpp, include/YoloDetect.h)
- ONNX Runtime wrapper for YOLOv8 segmentation
- Detects dynamic classes: person, car, motorbike, bus, train, truck, boat, bird, cat, dog, horse, sheep, cow, bear
- Outputs: bounding boxes, instance masks, class IDs, confidence scores

**FlowNetOnnx.h/cc** (src/FlowNetOnnx.cc, include/FlowNetOnnx.h)
- ONNX Runtime wrapper for optical flow estimation
- Supports FastFlowNet and NeuFlowV2
- Preprocessing: resize to multiples of 64, normalize pixel values
- Outputs: dense flow field (CV_32FC2)

**DynamicProbEstimator.h/cc** (src/DynamicProb/DynamicProbEstimator.cc)
- Fuses three sources of evidence:
  1. **Semantic (YOLO)**: Class-based priors (e.g., person → 0.9 dynamic)
  2. **Residual (FlowNet)**: Motion inconsistency magnitude
  3. **Epipolar**: Feature matching consistency between frames
- Log-odds fusion: `logit(p_final) = w_sem*logit(p_sem) + w_res*logit(p_res) + w_epi*logit(p_epi)`
- Temporal propagation: warps previous probability map using optical flow

**RosBridge.h/cc** (src/RosBridge.cc, include/RosBridge.h)
- Singleton for ROS1 publishing
- Publishes point clouds in camera frame:
  - `/ydm/static_cloud_cam`: Static points (high confidence)
  - `/ydm/static_semantic_cloud_cam`: Static + semantic labels
  - `/ydm/dynamic_cloud_cam`: Dynamic points (for visualization/clearing)
  - `/ydm/free_space_cloud_cam`: Free space for raycasting
- Publishes TF: `map → camera`
- Encodes dynamic probability in alpha channel: `alpha = 255 * (1 - p_dyn)`

**PointCloudMapping.h/cc** (src/PointCloudMapping.cc, include/PointCloudMapping.h)
- Separate thread for dense point cloud generation
- Processes keyframes from queue (`mlNewKeyFrames`)
- Generates RGBA point clouds from RGB-D images
- Applies voxel grid and statistical outlier filtering
- Separates static/dynamic/semantic clouds based on masks
- Publishes via RosBridge when `YDM_ROS=1`

### Threading Model

- **Main thread**: Tracking (pose estimation)
- **LocalMapping thread**: Keyframe processing, local bundle adjustment
- **LoopClosing thread**: Loop detection, pose graph optimization
- **Viewer thread**: Pangolin visualization
- **PointCloudMapping thread**: Dense cloud generation + ROS publishing

### ROS Workspace (ros_ws/)

**ydm_octomap_bridge**:
- Subscribes to YDM point clouds
- Builds OctoMap (3D occupancy grid)
- Publishes `/octomap_full`, `/ydm/projected_map`
- Decodes dynamic probability from alpha channel

**ydm_move_base_demo**:
- Navigation stack integration (move_base, costmap_2d)
- Costmap layers:
  - `ydm_static`: Marking + clearing (static obstacles)
  - `ydm_dynamic`: Clearing only (avoid marking people as permanent obstacles)
  - `ydm_free`: Force clearing (recover occluded areas)

**ydm_exploration_planner**:
- Autonomous exploration using dynamic maps
- Frontier-based exploration with dynamic obstacle avoidance

### Data Flow

```
RGB-D Image → Frame → Tracking → KeyFrame → LocalMapping → Map
                ↓                    ↓
            YOLO/FlowNet      PointCloudMapping
                ↓                    ↓
         DynamicProbEstimator    RosBridge
                ↓                    ↓
         Feature Filtering      ROS Topics → OctoMap/Costmap
```

## Important Code Locations

### Dynamic Detection Pipeline
- YOLO integration: `src/Tracking.cc:~600` (detection call), `src/YoloDetect.cpp` (inference)
- FlowNet integration: `src/Tracking.cc:5326` (GlobalFlowDynamicDetection), `src/FlowNetOnnx.cc` (inference)
- Probability fusion: `src/Tracking.cc:733` (ComputeDynamicProbabilities), `src/DynamicProb/DynamicProbEstimator.cc`
- Feature filtering: `src/Tracking.cc:2300` (VerifyAndPruneFeatures)

### ROS Integration
- Point cloud publishing: `src/RosBridge.cc` (PublishPointCloud methods)
- TF broadcasting: `src/RosBridge.cc` (PublishTF)
- Dense cloud generation: `src/PointCloudMapping.cc` (viewer thread)
- OctoMap integration: `ros_ws/src/ydm_octomap_bridge/src/dynprob_grid_mapper.cpp`

### Configuration
- Build system: `CMakeLists.txt` (line 4: `YDM_WITH_ROS` option, line 58: ONNX Runtime path)
- Build script: `build.sh` (handles third-party libs, vocabulary, ROS workspace)
- Run scripts: `run_dynamic.sh` (full config example), `run_gazebo_turtlebot.sh` (Gazebo demo)

## Development Notes

### Coordinate Frames

**ORB-SLAM3 (Optical Frame)**:
- X: right, Y: down, Z: forward (camera optical axis)

**ROS (Camera Frame)**:
- X: forward, Y: left, Z: up (REP-103 standard)

**Transformation** (default `CAMERA_OPTICAL` mode):
```
x_ros = z_orb   (forward)
y_ros = -x_orb  (left)
z_ros = -y_orb  (up)
```

If point clouds appear upside-down in RViz, try `YDM_ROS_TRANSFORM_MODE=FLIP_Z`.

### Dynamic Probability Encoding

Point cloud alpha channel stores static weight:
```
alpha = 255 * (1 - p_dyn)

Examples:
  alpha = 0   → p_dyn = 1.0 (100% dynamic, e.g., moving person)
  alpha = 128 → p_dyn = 0.5 (uncertain)
  alpha = 255 → p_dyn = 0.0 (100% static, e.g., wall)
```

OctoMap and Costmap can use alpha to weight occupancy updates or filter points.

### Common Tuning Scenarios

**Too many false positives (static objects marked as dynamic)**:
- Decrease `YDM_DYNPROB_TAU_DROP` (e.g., 0.55 → 0.50)
- Decrease `YDM_REFINE_DILATE` (e.g., 7 → 3)
- Increase `YDM_YOLO_CONF_TH` (e.g., 0.5 → 0.6)

**Too many false negatives (dynamic objects not filtered)**:
- Increase `YDM_DYNPROB_TAU_DROP` (e.g., 0.55 → 0.65)
- Increase `YDM_REFINE_DILATE` (e.g., 7 → 9)
- Decrease `YDM_OBS_STRIDE` (e.g., 3 → 1, more frequent detection)

**Flickering/unstable detection**:
- Enable temporal smoothing: `YDM_REF_TEMPORAL=1`, `YDM_FLOW_SMOOTH=1`
- Increase `YDM_REF_ALPHA_OFF` (slower decay, e.g., 0.08 → 0.15)
- Enable background peeling: `YDM_BG_PEEL=1`

**Performance issues**:
- Increase `YDM_OBS_STRIDE` (e.g., 2 → 5, less frequent detection)
- Increase `YDM_PCD_PIXEL_STRIDE` (e.g., 2 → 4, sparser point clouds)
- Enable async FlowNet: `YDM_FLOWNET_ASYNC=1`
- Disable debug visualization: `YDM_VIEW_DEBUG=0`

**OctoMap shows ground as walls (purple squares in RViz)**:
- Enable height filtering in `ros_ws/src/ydm_octomap_bridge/launch/octomap_from_ydm.launch`:
  ```xml
  <param name="pointcloud_min_z" value="0.05" />  <!-- Filter ground -->
  <param name="pointcloud_max_z" value="2.0" />   <!-- Filter ceiling -->
  ```
- Reset OctoMap: `rosservice call /octomap_server/reset`
- Verify: `rosparam get /octomap_server/pointcloud_min_z` should return 0.05

**Robot sees itself as obstacle**:
- Need to add self-filtering (not currently implemented)
- Workaround: Adjust camera mounting to minimize robot visibility

**Depth range issues**:
- Check consistency across: URDF sensor specs, OctoMap max_range, YDM_PCD_MAX_DEPTH, and Tracking.cc depth constants
- All should match (default: 0.1-5.0m for indoor navigation)
- Verify: `echo $YDM_PCD_MAX_DEPTH` and `rosparam get /octomap_server/sensor_model/max_range`

### Dependencies

**Core Libraries** (see `Dependencies.md`):
- OpenCV 4.2+
- Eigen3 3.1.0+
- Pangolin (visualization)
- PCL (point cloud processing)
- ONNX Runtime 1.20.1 (GPU-enabled, path in `CMakeLists.txt:58`)

**Third-Party (vendored in `Thirdparty/`)**:
- DBoW2 (bag-of-words place recognition)
- g2o (graph optimization)
- Sophus (Lie algebra)

**ROS1 (optional, if `YDM_WITH_ROS=1`)**:
- roscpp, tf2_ros, sensor_msgs, pcl_ros, cv_bridge, image_transport

**Python (for flow utilities)**:
- PyTorch, ONNX (for model export in `FastFlowNet/`, `NeuFlowV2/`)

### Testing

No formal unit test suite. Validation is done by running dataset demos:
- `./run_static.sh`: Verify basic SLAM works
- `./run_dynamic.sh`: Verify dynamic detection works
- `./run_gazebo_turtlebot.sh`: Verify ROS integration works

Flow utilities have ad-hoc test scripts:
- `FastFlowNet/test_tum_dataset.py`: Test flow inference on TUM dataset

### Diagnostic Scripts

Several diagnostic scripts are available for troubleshooting:
- `diagnose_octomap_walls.sh`: Check OctoMap parameters and point cloud height distribution
- `diagnose_robot_not_moving.sh`: Debug navigation issues
- `diagnose_spinning.sh`: Debug robot spinning behavior
- `diagnose_local_planner.sh`: Check local planner configuration
- `diagnose_map_continuity.sh`: Verify map consistency

### Coding Style

- C++14 required (see CMakeLists.txt)
- 4-space indentation, braces on their own line for functions
- Class names: PascalCase (e.g., `PointCloudMapping`)
- Methods: CamelCase (e.g., `GetAtlas`, `ComputeDynamicProbabilities`)
- Member variables: `m`/`mb`/`mp` prefix pattern (e.g., `mDynProbMap`, `mbOnlyTracking`, `mpAtlas`)
- Headers in `include/` with matching `.cc`/`.cpp` in `src/`

### Commit Conventions

No enforced convention. Recent history uses short numeric prefix + brief summary:
- `1-22 Code Save Adding Gazebo with my_slam, try run_gazebo_turtlebot.sh`
- `1-20 Code Save Adding DynamicProb and ros_ws updates for dynamic environment in gazebo`

When committing, describe:
- Dataset/config used
- Relevant `YDM_*` env changes
- Whether ROS was enabled
- Include screenshots/logs for visualization/mapping changes

## Related Documentation

- `AGENTS.md`: Build commands, coding style, commit guidelines
- `GAZEBO_TURTLEBOT_GUIDE.md`: Gazebo simulation setup and usage
- `DEPTH_FILTER_CONFIG.md`: Depth range configuration across all components (Chinese)
- `OCTOMAP_WALL_FIX.md`: Troubleshooting OctoMap ground/wall issues (Chinese)
- `ros_ws/README.md`: ROS workspace overview and quick start
- `ros_ws/OCTOMAP_COSTMAP_INTEGRATION.md`: Detailed OctoMap/Costmap integration guide
- `ros_ws/CODEX_PLAN_EXPLORATION.md`: Exploration planner documentation
- `Dependencies.md`: Third-party code and licenses
