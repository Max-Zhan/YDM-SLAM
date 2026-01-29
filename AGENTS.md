# Repository Guidelines (AGENTS)

## Scope
- This repo is C++14 + ROS1, built around ORB-SLAM3 with YDM extensions (YOLOv8, FlowNet, dynamic probability).
- Treat this file as the primary onboarding guide for agentic coding tasks.

## Project Layout
- `src/` and `include/`: core ORB-SLAM3 implementation plus YDM extensions.
- `Examples/`: dataset entrypoints and YAML configs.
- `run_*.sh`: wrapper scripts (often with hardcoded dataset paths).
- `Vocabulary/`: ORB vocabulary archive.
- `models/`, `FastFlowNet/`, `NeuFlowV2/`: ONNX models and flow utilities.
- `Thirdparty/`: vendored dependencies (DBoW2, g2o, Sophus).
- `ros_ws/`: ROS1 workspace for OctoMap / navigation demos.
- `build/`, `lib/`: CMake artifacts.
- `pcd/`, `pcd_dyn/`: point cloud outputs (when enabled).

## Build Commands
- Initial build (thirdparty + vocab + core targets):
  - `./build.sh`
- Incremental build (skip thirdparty):
  - `./build.sh rgbd`
  - `YDM_SKIP_THIRDPARTY=1 ./build.sh`
- Skip vocabulary extraction:
  - `YDM_SKIP_VOCAB=1 ./build.sh`
- Build with ROS support (compile-time):
  - `YDM_WITH_ROS=1 ./build.sh`
  - `cd ros_ws && catkin_make`
- AddressSanitizer build (CMake option):
  - `cmake -S . -B build -DYDM_ASAN=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo`
  - `cmake --build build --target rgbd_tum`
- Build a single target:
  - `cmake --build build --target rgbd_tum`
  - `cmake --build build --target flow_infer`
  - `cmake --build build --target rgbd_ros` (only if `YDM_WITH_ROS=ON`)

## Lint / Formatting
- No repo-wide lint or format tools are configured.
- Do not auto-reformat large files; keep diffs minimal.
- A `.clang-format` exists only in `Thirdparty/Sophus/` (Google style, 2-space indent).
  - This is scoped to Sophus only and **must not** be applied to project code unless explicitly requested.
  - Project code uses 4-space indentation, not 2-space.

## Tests and Validation
- There is no formal unit test suite.
- Validation is typically dataset/demo-based.

### Single "Test" / Quick Validation
- Static RGB-D demo (single-run check):
  - `./run_static.sh`
- Dynamic RGB-D demo (single-run check):
  - `./run_dynamic.sh`
- Flow utility check (hardcoded dataset path inside script):
  - `python FastFlowNet/test_tum_dataset.py`
- Flow inference tool (manual optical flow test):
  - `./tools/flow_infer <args>` (see `tools/flow_infer.cc` for usage)

Notes:
- `run_*.sh` scripts have hardcoded dataset paths. Update paths or set env vars before running.
- ROS stack validation uses `./run_ros.sh` and `./run_gazebo_turtlebot.sh`.
- Python utilities in `tools/`: `pcd_to_gif.py`, `merge_pcds.py`, `inspect_onnx_io.py`.

## Runtime / Demo Commands
- Static demo: `./run_static.sh`
- Dynamic demo: `./run_dynamic.sh`
- ROS visualization stack: `./run_ros.sh` (supports `--with-slam`)
- Gazebo + TurtleBot: `./run_gazebo_turtlebot.sh`
- Tools: `./tools/flow_infer` (built by `flow_infer` target)

## Debugging (ROS/Nav)
- TF / SLAM / map->odom chain: `./diagnose_tf.sh`, `./diagnose_slam.sh`, `./diagnose_map_continuity.sh`
- Planning / MBF / spinning: `./diagnose_planning_failure.sh`, `./diagnose_mbf_costmap.sh`, `./diagnose_spinning.sh`, `./diagnose_local_planner.sh`
- Robot not moving: `./diagnose_robot_not_moving.sh`
- OctoMap artifacts: `./diagnose_octomap_walls.sh`

## Environment Configuration
- All runtime configuration uses `YDM_*` environment variables.
- Examples:
  - `YDM_ROS=1` to enable ROS publishing at runtime.
  - `YDM_WITH_ROS=1` to enable ROS compilation.
  - `YDM_YOLO_MODEL_PATH`, `YDM_FLOW_NET_MODEL_PATH` for ONNX models.
  - `YDM_DYNPROB_TAU_DROP`, `YDM_OBS_STRIDE`, `YDM_REF_TEMPORAL` for dynamic filtering.

## Code Style Guidelines

### Language and Formatting
- C++14 is required (see `CMakeLists.txt`).
- 4-space indentation.
- Braces on their own line for functions and class methods.
- Keep file-level formatting consistent with surrounding code.

### Includes and Headers
- Use include guards in headers: `#ifndef FILE_H` / `#define FILE_H`.
- Prefer local headers with quotes and system headers with angle brackets.
- Avoid `using namespace std;` in headers; it is used in some `.cc` files but should not be added to headers.
- Typical include ordering (follow local file conventions):
  - Project headers
  - Third-party headers (OpenCV, Eigen, Sophus, etc.)
  - STL headers

### Naming Conventions
- Namespaces: `ORB_SLAM3`.
- Classes: PascalCase (e.g., `PointCloudMapping`).
- Methods: CamelCase (e.g., `ComputeDynamicProbabilities`).
- Member variables: `m`/`mb`/`mp`/`mn` prefixes (e.g., `mDynProbMap`, `mbOnlyTracking`, `mpAtlas`, `mnLastRelocFrameId`).
- Constants/macros: UPPER_CASE (e.g., `FRAME_GRID_ROWS`).
- Filenames: `.h` in `include/`, `.cc` or `.cpp` in `src/` with matching names.

### Types and Data Structures
- Use `cv::Mat` for image/flow buffers; preserve expected types (e.g., `CV_32FC2` for flow).
- Use `Eigen::Matrix` and `Eigen::Vector` types consistently when in pose/math code.
- Prefer `nullptr` in new code, but keep existing style when editing legacy blocks.

### Error Handling and Logging
- The codebase favors early returns and `std::cout`/`std::cerr` logging over exceptions.
- Check file existence and parameter parsing results; emit clear error messages.
- Environment variables are read via `std::getenv`, parsed with `std::stoi`, often guarded by `try/catch` with defaults.

### Threading and Ownership
- Many components are raw-pointer based; follow existing ownership rules (e.g., `mpAtlas`, `mpViewer`).
- Use `std::mutex`, `std::unique_lock`, and `std::lock_guard` for shared state.
- Be careful with static caches for environment variables (used in `Tracking.cc`).

## ROS-Specific Notes
- ROS1 integration is compiled only with `YDM_WITH_ROS=ON`.
- Runtime publishing is controlled by `YDM_ROS=1`.
- The ROS workspace lives in `ros_ws/` and uses `catkin_make`.

## Build Artifacts and Generated Files
- `build/`, `lib/` are CMake build outputs.
- `tools/flow_infer` is a compiled utility (built from `tools/flow_infer.cc`).
- `pcd/`, `pcd_dyn/`, `ydm_debug/`, `frames/` may be created by runtime scripts.
- Trajectory outputs: `KeyFrameTrajectory.txt`, `CameraTrajectory.txt`, `kf_*.txt`, `f_*.txt`.
- Do not commit generated artifacts unless explicitly requested (see `.gitignore`).

## Commit / PR Notes
- No enforced commit message convention; recent history uses a numeric prefix + brief summary.
- When relevant, include dataset/config info and any `YDM_*` env changes in PR descriptions.

## Cursor / Copilot Rules
- No `.cursor/rules`, `.cursorrules`, or `.github/copilot-instructions.md` files are present in this repo.
