# 配置重构迁移指南

## 概述
所有参数已从启动脚本迁移到独立配置文件，方便调节和维护。

## 配置文件位置

### 1. SLAM 底层参数
**文件**: `config/ydm_env.sh`
**包含内容**:
- YOLO/FlowNet 模型路径
- 观测调度策略（OBS_STRIDE）
- 动态概率阈值（DYNPROB_TAU_DROP）
- 背景剥离（BG_PEEL）
- ROS 发布配置

**如何修改**:
```bash
vim config/ydm_env.sh
# 修改后重新运行启动脚本即可生效
./run_gazebo_turtlebot.sh
```

### 2. 探索规划参数
**文件**: `ros_ws/src/ydm_exploration_planner/config/exploration.yaml`
**包含内容**:
- 观测姿态范围（r_min, r_max）
- 前沿检测阈值（lethal_th）
- 路径约束（unknown_ratio_max）
- 效用函数权重（lambda_dyn）

**如何修改**:
```bash
vim ros_ws/src/ydm_exploration_planner/config/exploration.yaml
# 修改后需重启探索节点
rosnode kill /ydm_frontier_explorer
# 或者重启整个导航栈
```

### 3. 路径规划参数
**文件**: `ros_ws/src/ydm_move_base_demo/config/mbf_planners.yaml`
**包含内容**:
- Theta* 规划器参数
- 未知空间约束
- 路径平滑系数

**如何修改**:
```bash
vim ros_ws/src/ydm_move_base_demo/config/mbf_planners.yaml
# 修改后需重启 move_base_flex
rosnode kill /move_base_flex
```

## 常见调节场景

### 让机器人更激进（敢走窄路/未知区域）
编辑 `mbf_planners.yaml`:
```yaml
YdmThetaStar:
  unknown_ratio_max: 0.95  # 允许 95% 路径为未知
  lethal_th: 60           # 提高障碍物阈值
```

### 降低动态物体敏感度
编辑 `config/ydm_env.sh`:
```bash
export YDM_DYNPROB_TAU_DROP=0.70  # 从 0.55 提高到 0.70
```

### 提高探索效率
编辑 `exploration.yaml`:
```yaml
r_max: 3.0              # 增大观测距离
publish_rate_hz: 0.5    # 降低规划频率（减少 CPU 占用）
```

## 备份位置
所有原始文件已备份到:
`backups/config_refactor_20260130_140118/`

## 回滚方法
如果新配置出现问题，可以恢复备份:
```bash
cp backups/config_refactor_20260130_140118/run_gazebo_turtlebot.sh .
cp -r backups/config_refactor_20260130_140118/ydm_exploration_launch_backup/* ros_ws/src/ydm_exploration_planner/launch/
cp -r backups/config_refactor_20260130_140118/ydm_move_base_config_backup/* ros_ws/src/ydm_move_base_demo/config/
```
