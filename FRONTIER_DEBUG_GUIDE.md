# 前沿点检测问题修复指南

## 问题现象
目标总是选择不出来，机器人动不了

## 已添加的调试功能

### 1. ComputeStance 详细日志
现在当stance计算失败时，会输出详细的失败统计：
```
[ComputeStance] FAILED for cluster at (x, y)
  checked=240 out_of_bounds=0 unknown=50 lethal=150 dyn_blocked=40
```

**解读**:
- `checked`: 总共检查的位置数
- `out_of_bounds`: 超出地图边界的位置
- `unknown`: 未知空间（不适合作为观测点）
- `lethal`: 致命障碍物位置（costmap值 >= lethal_th）
- `dyn_blocked`: 动态概率过高的位置

### 2. 前沿点处理日志
```
[Frontier] Processing N valid clusters
[Frontier] NO valid stance found! clusters=5 cooldown_skipped=0
[Frontier] No valid clusters! frontiers=100 clusters=5 robot_yaw=1.57
```

### 3. 规划失败详细诊断
当没有目标可用时，会输出完整的诊断报告：
```
============================================================
[Frontier] ⚠️  NO GOALS AVAILABLE!
============================================================
Diagnosis:
  frontiers detected: 150
  clusters formed: 8
  valid_clusters (with stance): 5
  planned_clusters: 2
  plan_attempts: 5
  plan_fail: 2
  constraint_fail: 1
  lock_skipped: 0
  angle_rejected (>60 deg): 3

Possible solutions:
  🔧 Some/all goals have large angle penalties!
     Try: rosparam set /ydm_frontier_explorer/max_yaw_change 1.57  # 90 deg
     Or:  rosparam set /ydm_frontier_explorer/lambda_heading 20.0
  🔧 Planning failures detected
     Check: costmap inflation, lethal_th (current: 100)
  🔧 Path constraint violations
     Check: unknown_ratio_max (current: 0.2)
============================================================
```

## 使用诊断工具

### 运行诊断脚本
```bash
./diagnose_frontier.sh
```

这会检查：
1. ROS节点状态
2. 话题发布频率
3. 关键参数配置
4. 实时监控输出

### 手动查看日志
```bash
# 查看带诊断信息的日志
rosrun ydm_exploration_planner ydm_frontier_explorer | grep -E '(Frontier|ComputeStance|Planning)'
```

## 常见问题与解决方案

### 问题1: no_valid_stance (最常见)
**症状**: 有frontiers和clusters，但`valid_clusters=0`

**可能原因**:
1. **lethal_th 太低** - costmap膨胀后所有位置都是致命的
2. **dyn_block_th 太低** - 动态概率过滤太严格
3. **r_min/r_max 范围太窄** - 搜索范围不够

**解决方案**:
```bash
# 方案1: 放宽障碍物阈值
rosparam set /ydm_frontier_explorer/lethal_th 150

# 方案2: 提高动态阈值（允许更多不确定区域）
rosparam set /ydm_frontier_explorer/dyn_block_th 0.8

# 方案3: 扩大观测距离范围
rosparam set /ydm_frontier_explorer/r_max 2.5
rosparam set /ydm_frontier_explorer/r_min 0.3

# 方案4: 增加角度搜索步长（搜索更多方向）
rosparam set /ydm_frontier_explorer/stance_angle_step_deg 10.0
```

### 问题2: angle_rejected (新问题)
**症状**: `valid_clusters > 0` 但 `planned_clusters=0`，所有目标`angle_rejected`

**原因**: 我们添加的角度约束太严格，所有目标都被二次惩罚

**解决方案**:
```bash
# 临时方案: 放宽角度限制
rosparam set /ydm_frontier_explorer/max_yaw_change 1.57  # 90度
rosparam set /ydm_frontier_explorer/lambda_heading 30.0  # 降低惩罚

# 或完全禁用角度惩罚（不推荐，但可以测试）
rosparam set /ydm_frontier_explorer/lambda_heading 0.0
rosparam set /ydm_frontier_explorer/yaw_change_penalty_factor 0.0
```

### 问题3: plan_fail
**症状**: stance找到了，但路径规划失败

**原因**: RRT*/ThetaStar无法在costmap中找到无碰撞路径

**解决方案**:
```bash
# 检查costmap膨胀
rostopic echo /ydm/global_costmap_inflated -n 1

# 如果膨胀太大，调整inflation_radius（在move_base配置中）
# 或临时切换到move_base规划器（跳过约束）
rosparam set /ydm_frontier_explorer/planner_type move_base
```

### 问题4: constraint_fail
**症状**: 路径规划成功，但约束检查失败

**原因**: 路径中未知空间比例超过`unknown_ratio_max`

**解决方案**:
```bash
# 放宽未知空间约束（探索任务应该允许更多未知）
rosparam set /ydm_frontier_explorer/unknown_ratio_max 0.5
rosparam set /ydm_frontier_explorer/max_unk_run 5.0
```

### 问题5: all_cooldown
**症状**: 所有clusters都在冷却期

**原因**: 之前所有目标都失败过，正在cooldown

**解决方案**:
```bash
# 缩短cooldown时间
rosparam set /ydm_frontier_explorer/cooldown_duration 10.0

# 或重启节点清除cooldown状态
rosnode kill /ydm_frontier_explorer
# 然后重新启动
```

### 问题6: no_frontiers
**症状**: 根本检测不到frontiers

**原因**: 
1. 环境已完全探索
2. global_static 地图未正常发布
3. free_th参数设置不当

**解决方案**:
```bash
# 检查地图发布
rostopic echo /ydm/global_static -n 1

# 调整free_th阈值
rosparam set /ydm_frontier_explorer/free_th 30

# 检查是否有未知空间
rosrun map_server map_saver -f test_map
# 然后用GIMP/其他工具查看地图
```

## 推荐的初始参数调整

如果遇到"动不了"的问题，先尝试这组参数：

```bash
# 放宽所有约束，确保能选出目标
rosparam set /ydm_frontier_explorer/lethal_th 150
rosparam set /ydm_frontier_explorer/dyn_block_th 0.8
rosparam set /ydm_frontier_explorer/r_max 2.5
rosparam set /ydm_frontier_explorer/max_yaw_change 1.57
rosparam set /ydm_frontier_explorer/lambda_heading 30.0
rosparam set /ydm_frontier_explorer/unknown_ratio_max 0.5
rosparam set /ydm_frontier_explorer/min_cluster_cells 8
```

然后观察日志，逐步收紧约束以保护SLAM。

## 监控命令

### 实时查看诊断输出
```bash
# 启动带调试的节点
rosrun ydm_exploration_planner ydm_frontier_explorer | tee frontier_debug.log
```

### 查看特定信息
```bash
# 只看前沿点统计
rosrun ydm_exploration_planner ydm_frontier_explorer 2>&1 | grep "\[Frontier\]"

# 只看stance失败原因
rosrun ydm_exploration_planner ydm_frontier_explorer 2>&1 | grep "\[ComputeStance\]"

# 只看规划失败
rosrun ydm_exploration_planner ydm_frontier_explorer 2>&1 | grep "\[Planning\]"
```

### 查看RViz可视化
确保在RViz中添加以下话题：
- `/ydm_frontier_explorer/frontier_points` (前沿点)
- `/ydm_frontier_explorer/frontier_clusters` (前沿聚类)
- `/ydm_frontier_explorer/selected_goal` (选中的目标)
- `/ydm_frontier_explorer/global_plan` (规划的路径)

## 回滚到无角度约束版本

如果角度约束导致完全无法探索，可以临时禁用：

```bash
# 禁用角度惩罚
rosparam set /ydm_frontier_explorer/lambda_heading 0.0
rosparam set /ydm_frontier_explorer/yaw_change_penalty_factor 0.0

# 或者回滚代码
cd /home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws/src/ydm_exploration_planner
git stash  # 暂存当前修改
catkin_make --pkg ydm_exploration_planner
```

## 下一步

1. 运行 `./diagnose_frontier.sh` 获取系统状态
2. 查看日志中的详细诊断信息
3. 根据诊断报告调整参数
4. 如果问题持续，提供日志片段以便进一步分析

---

**关键要点**: 新添加的角度约束可能过于严格，导致所有目标被拒绝。如果遇到这种情况，首先放宽`max_yaw_change`和降低`lambda_heading`，然后逐步收紧。
