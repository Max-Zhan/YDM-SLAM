# Architectural Comparison: Reference Methods vs. Current Project

This document summarizes the distinctions between the reference codebases (located in `gitcode/`) and the current DynamicSLAM implementation.

## 1. Reference Methods (Legacy/External)

### A. 3D Active Metric-Semantic SLAM
*Found in: `gitcode/kr_3d_active_ms_slam/`*

*   **Semantic Perception**:
    *   Uses YOLOv8 for instance segmentation.
    *   Projects RGB-D into point clouds with semantic/instance/confidence labels.
    *   *Code*: `gitcode/kr_3d_active_ms_slam/semantic_detection/rgb_sem_segmentation/src/detect.py`
*   **Semantic SLAM**:
    *   SLOAM factor graph (GTSAM iSAM2) fuses odometry with semantic measurements.
    *   Includes active loop closure interfaces and information gain evaluation.
    *   *Code*: `generic_sloam/sloam/src/core/activeSlamInputNode.cpp`, `graph.cpp`
*   **Active Exploration**:
    *   Based on Fast-Planner/BG-Planner.
    *   Uses online voxel map + ESDF.
    *   Features frontier detection, viewpoint sampling, and trajectory optimization.
    *   *Code*: `planner/active_perception/src/frontier_finder.cpp`
*   **Semantic-Aware Heading**:
    *   Adds semantic penalties (e.g., door locations) to heading planning to guide view orientation.
    *   *Code*: `planner/plan_manage/include/plan_manage/kino_yaw.hpp`
*   **Map Input**:
    *   `MapROS` handles VIO and SLOAM odometry updates.

### B. ASEP (Autonomous Semantic Exploration Planner)
*Found in: `gitcode/Milas et al...`*

*   **Visual SLAM**: ORB-SLAM3 (RGB-D) + IMU to mitigate loop jump; uses OctoMap.
*   **Semantic Mapping**: HRNet segmentation + mask + depth to estimate 3D object positions (labeled object set).
*   **Active Strategy**:
    *   Frontier-based candidate generation.
    *   **Utility Function**: Geometric Gain + Semantic Gain (sum of inverse distances to discovered objects).
*   **Planning**: RRT* with state validity checking for safety.

### C. larics_motion_planning
*Found in: `gitcode/larics_motion_planning/`*

*   General ROS motion planning library (RRT, Global/Local planning, OctoMap adapter).
*   Does not contain the full "Active SLAM/Visual Semantic Loop" pipeline.

---

## 2. Strategic Comparison (Them vs. Us)

### Goal & Focus
*   **Them (Reference)**: Active Exploration + Semantic Labeling + Loop Closure Information Gain. The exploration is tightly coupled with mapping completeness.
*   **Us (Current)**: **Dynamic Scene Robustness + Dynamic Risk Map Navigation**. The focus is on stability in changing environments and navigating safely around dynamic threats.

### Semantic Usage
*   **Them**: Semantics serve as an **exploration utility** or loop closure cue (e.g., "look at the door," "gain info from object").
*   **Us**: Semantics are used for **Dynamic Object Removal** (cleaning) and **Dynamic Probability Estimation** (tracking prob).
    *   *Key Files*: `include/Frame.h`, `src/DynamicProb/DynamicProbEstimator.cc`

### Motion & Active Planning
*   **Them**: Frontier-NBV + Information Gain + Trajectory Optimization (Fast-Planner) or RRT*.
*   **Us**: **Theta* Global Planning** on global/local costmaps, using dynamic probability as a cost penalty.
    *   *Key File*: `ros_ws/src/ydm_exploration_planner/src/ydm_theta_star_planner.cpp`
