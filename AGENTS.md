# Repository Guidelines

## Project Structure & Module Organization
- `src/` and `include/` contain the core ORB-SLAM3 implementation plus YDM extensions (dynamic objects, YOLO, FlowNet).
- `Examples/` holds dataset entrypoints and YAML configs; wrapper scripts live at the repo root (`run_*.sh`).
- `Vocabulary/` contains the ORB vocabulary archive; `models/`, `FastFlowNet/`, and `NeuFlowV2/` store ONNX models and flow utilities.
- `Thirdparty/` is vendored dependencies; `ros_ws/` is the ROS1 workspace for OctoMap/move_base demos.
- Build artifacts land in `build/` and `lib/`; point clouds are written to `pcd/` and `pcd_dyn/` when enabled.

## Build, Test, and Development Commands
- `./build.sh` builds third-party libs, extracts the vocabulary, and compiles core targets.
- `./build.sh rgbd` skips third-party builds for a quicker incremental rebuild.
- `YDM_SKIP_THIRDPARTY=1 ./build.sh` or `YDM_SKIP_VOCAB=1 ./build.sh` to skip steps explicitly.
- `YDM_WITH_ROS=1 ./build.sh` enables ROS targets; build the overlay with `cd ros_ws && catkin_make`.
- `./run_static.sh` and `./run_dynamic.sh` launch RGB-D demos (update dataset paths inside the scripts).
- `./run_ros.sh` launches the ROS visualization stack; run SLAM separately with `YDM_ROS=1`.

## Coding Style & Naming Conventions
- C++14 is required (see `CMakeLists.txt`); follow existing ORB-SLAM3 formatting.
- Use 4-space indentation, braces on their own line for functions, and keep headers in `include/` with matching `.cc`/`.cpp` in `src/`.
- Class names are PascalCase; methods are CamelCase (e.g., `GetAtlas`); members follow the `m`/`mb`/`mp` prefix pattern.
- Environment variables and build toggles are `YDM_*` (e.g., `YDM_WITH_ROS`, `YDM_FLOW_NET_MODEL_PATH`).

## Testing Guidelines
- There is no first-party unit test suite; validation is typically done by running dataset demos.
- Flow utilities include ad-hoc scripts such as `FastFlowNet/test_tum_dataset.py`; use them when touching flow code.
- Third-party tests (e.g., `Thirdparty/Sophus`) are optional and not part of the main workflow.

## Commit & Pull Request Guidelines
- No enforced convention; recent history uses a short numeric prefix plus a brief summary. Keep messages concise and scoped (e.g., `Tracking: tune dynprob thresholds`).
- PRs should describe the dataset/config used, list relevant `YDM_*` env changes, and note whether ROS was enabled.
- For visualization or mapping changes, include screenshots or logs (e.g., RViz output, timing summaries) when possible.
