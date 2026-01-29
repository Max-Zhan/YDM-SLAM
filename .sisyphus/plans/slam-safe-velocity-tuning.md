# SLAM-Safe Velocity Tuning

## TL;DR

> **Quick Summary**: 大幅降低 move_base 速度和加速度限制，防止 ORB-SLAM3 在导航过程中因运动模糊而跟踪失败。
> 
> **Deliverables**: 
> - 修改后的速度配置文件（3个 YAML 文件）
> 
> **Estimated Effort**: Quick
> **Parallel Execution**: NO - sequential
> **Critical Path**: Task 1 → Task 2 → Task 3

---

## Context

### Original Request
用户报告：规划完成后机器人快速移动导致 ORB-SLAM3 跟踪失败。

### 当前速度配置

| 参数 | 当前值 | 问题 |
|------|--------|------|
| `max_vel_x` | 0.06 m/s | 对视觉SLAM仍然太快 |
| `max_vel_theta` | 0.10 rad/s | 旋转对SLAM杀伤力最大 |
| `acc_lim_x` | 0.10 m/s² | 加速过快导致突然运动模糊 |
| `acc_lim_theta` | 0.20 rad/s² | 旋转加速太快 |

### 推荐新值

根据 ORB-SLAM3 的特点，**纯旋转** 和 **突然启动** 是跟踪失败的主要原因：

| 参数 | 新值 | 说明 |
|------|------|------|
| `max_vel_x` | **0.03 m/s** | 3 cm/秒，极慢但稳定 |
| `max_vel_theta` | **0.05 rad/s** | ~3°/秒，非常慢的旋转 |
| `acc_lim_x` | **0.03 m/s²** | 平滑加速 |
| `acc_lim_theta` | **0.05 rad/s²** | 平滑旋转加速 |

---

## Work Objectives

### Core Objective
将速度限制降低到 ORB-SLAM3 可以稳定跟踪的水平。

### Must Have
- 线速度 ≤ 0.03 m/s
- 角速度 ≤ 0.05 rad/s
- 加速度平滑（≤ 0.03 m/s², ≤ 0.05 rad/s²）

### Must NOT Have
- 不要更改全局规划器配置
- 不要更改 costmap 配置
- 不要更改 TF 相关配置

---

## Verification Strategy

### Test Decision
- **Infrastructure exists**: YES (Gazebo simulation)
- **User wants tests**: Manual-only
- **Framework**: Gazebo + ROS

### Manual QA
每个任务完成后重启导航栈并观察：
1. 机器人是否平滑启动（无突然加速）
2. SLAM 是否保持跟踪（观察 RViz 中的 camera pose 是否稳定更新）
3. 机器人是否能够完成导航目标

---

## TODOs

- [x] 1. 修改 base_local_planner.yaml

  **What to do**:
  - 将 `max_vel_x` 从 0.06 改为 **0.03**
  - 将 `min_vel_x` 从 0.02 改为 **0.01**
  - 将 `escape_vel` 从 -0.05 改为 **-0.02**
  - 将 `max_vel_theta` 从 0.10 改为 **0.05**
  - 将 `min_in_place_vel_theta` 从 0.04 改为 **0.02**
  - 将 `acc_lim_x` 从 0.10 改为 **0.03**
  - 将 `acc_lim_theta` 从 0.20 改为 **0.05**
  - 添加注释说明这是为 ORB-SLAM3 跟踪稳定性优化

  **Must NOT do**:
  - 不要修改 goal_tolerance 或 scoring 参数

  **Recommended Agent Profile**:
  - **Category**: `quick`
  - **Skills**: [`git-master`]

  **References**:
  - `ros_ws/src/ydm_move_base_demo/config/base_local_planner.yaml:10-19` - 当前速度配置

  **Acceptance Criteria**:
  - [x] 文件中 max_vel_x = 0.03
  - [x] 文件中 max_vel_theta = 0.05
  - [x] 文件中 acc_lim_x = 0.03
  - [x] 文件中 acc_lim_theta = 0.05
  - [x] 运行 `grep max_vel ros_ws/src/ydm_move_base_demo/config/base_local_planner.yaml` 确认值已更改

  **Commit**: YES
  - Message: `fix(nav): reduce velocity limits for SLAM tracking stability`
  - Files: `ros_ws/src/ydm_move_base_demo/config/base_local_planner.yaml`

---

- [x] 2. 修改 teb_local_planner.yaml（备用规划器）

  **What to do**:
  - 将 `max_vel_x` 从 0.08 改为 **0.03**
  - 将 `max_vel_x_backwards` 从 0.04 改为 **0.02**
  - 将 `max_vel_theta` 从 0.12 改为 **0.05**
  - 将 `acc_lim_x` 从 0.15 改为 **0.03**
  - 将 `acc_lim_theta` 从 0.25 改为 **0.05**

  **Must NOT do**:
  - 不要修改 TEB 的优化参数或障碍物参数

  **Recommended Agent Profile**:
  - **Category**: `quick`
  - **Skills**: [`git-master`]

  **References**:
  - `ros_ws/src/ydm_move_base_demo/config/teb_local_planner.yaml:18-22` - 当前 TEB 速度配置

  **Acceptance Criteria**:
  - [x] TEB max_vel_x = 0.03
  - [x] TEB max_vel_theta = 0.05
  - [x] 运行 `grep max_vel ros_ws/src/ydm_move_base_demo/config/teb_local_planner.yaml` 确认

  **Commit**: Groups with Task 1

---

- [x] 3. 降低 recovery 行为的旋转速度

---

- [x] 4. 修复 MBF controller 参数命名空间

  **What to do**:
  - `base_local_planner.yaml` 顶层键从 `TrajectoryPlannerROS:` 改为 `TrajectoryPlanner:`（匹配 `controllers` 里的 name）
  - `teb_local_planner.yaml` 顶层键从 `TebLocalPlannerROS:` 改为 `TEB:`（匹配 `controllers` 里的 name）

  **Why**:
  - MBF 按 controller instance name 读取参数；用 class 名会导致参数未生效，回退到默认较大速度

  **What to do**:
  - 在 `mbf_recovery_behaviors.yaml` 中：
  - 将 `acc_lim_th` 从 3.2 改为 **0.05**
  - 将 `max_rotational_vel` 从 0.1 改为 **0.05**
  - 将 `min_rotational_vel` 从 0.05 改为 **0.02**

  **Why**:
  - 虽然 rotate_recovery 目前被注释掉，但如果未来启用，这些值会导致 SLAM 失败
  - 保持配置一致性

  **Must NOT do**:
  - 不要启用被注释的 rotate_recovery

  **Recommended Agent Profile**:
  - **Category**: `quick`
  - **Skills**: [`git-master`]

  **References**:
  - `ros_ws/src/ydm_move_base_demo/config/mbf_recovery_behaviors.yaml:19-24` - recovery 旋转配置

  **Acceptance Criteria**:
  - [x] acc_lim_th = 0.05
  - [x] max_rotational_vel = 0.05
  - [x] 运行 `grep rotational ros_ws/src/ydm_move_base_demo/config/mbf_recovery_behaviors.yaml` 确认

  **Commit**: Groups with Task 1

---

## Commit Strategy

| After Task | Message | Files |
|------------|---------|-------|
| 1, 2, 3 | `fix(nav): reduce velocity limits for SLAM tracking stability` | base_local_planner.yaml, teb_local_planner.yaml, mbf_recovery_behaviors.yaml |

---

## Success Criteria

### Verification Commands
```bash
# 确认所有速度限制已更新
grep -E "max_vel|acc_lim" ros_ws/src/ydm_move_base_demo/config/base_local_planner.yaml
grep -E "max_vel|acc_lim" ros_ws/src/ydm_move_base_demo/config/teb_local_planner.yaml

# 重启导航栈后验证
# 1. 在 Gazebo 中设置导航目标
# 2. 观察机器人是否平滑移动
# 3. 观察 RViz 中 camera_pose 是否持续更新（SLAM 未丢失）
```

### Final Checklist
- [x] max_vel_x ≤ 0.03 m/s
- [x] max_vel_theta ≤ 0.05 rad/s
- [x] acc_lim_x ≤ 0.03 m/s²
- [x] acc_lim_theta ≤ 0.05 rad/s²
- [~] 机器人能够完成导航而不丢失 SLAM 跟踪 (BLOCKED: 震荡检测 - 速度太慢)
