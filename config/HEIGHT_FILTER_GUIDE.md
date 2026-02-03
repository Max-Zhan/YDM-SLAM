# 高度过滤配置使用指南

## 概述
高度过滤控制哪些高度范围的点会被用于建图和导航规划。调整这些参数可以：
- 过滤掉地面噪点
- 忽略天花板/高处物体
- 精确检测特定高度的障碍物（如桌面、台阶）

## 配置参数位置

### 方法 1: 环境变量（推荐 - 临时测试）
直接在启动前设置环境变量：

```bash
# 设置 OctoMap 高度过滤
export OCTOMAP_MIN_Z=0.10
export OCTOMAP_MAX_Z=2.5

# 设置 2D Costmap 障碍物高度过滤
export OBSTACLE_MIN_Z=0.10
export OBSTACLE_MAX_Z=2.5

# 启动系统
./run_gazebo_turtlebot.sh
```

### 方法 2: 修改启动脚本默认值（推荐 - 永久配置）
编辑 `run_gazebo_turtlebot.sh` 中的默认值：

```bash
vim run_gazebo_turtlebot.sh

# 找到以下行（约第 220 行）:
OCTOMAP_MIN_Z="${OCTOMAP_MIN_Z:-0.05}"    # 修改 0.05
OCTOMAP_MAX_Z="${OCTOMAP_MAX_Z:-2.0}"     # 修改 2.0
OBSTACLE_MIN_Z="${OBSTACLE_MIN_Z:-0.05}"  # 修改 0.05
OBSTACLE_MAX_Z="${OBSTACLE_MAX_Z:-3.0}"   # 修改 3.0
```

## 参数说明

### OCTOMAP_MIN_Z / OCTOMAP_MAX_Z
**作用**: 控制 3D OctoMap（八叉树地图）的高度范围
**影响**: 
- RViz 中的 3D 点云可视化
- `/octomap_binary` 话题的内容

**默认值**: 0.05m ~ 2.0m

### OBSTACLE_MIN_Z / OBSTACLE_MAX_Z
**作用**: 控制 2D Costmap 中障碍物的检测高度
**影响**: 
- 路径规划（直接影响哪些物体被认为是障碍）
- `/ydm/global_costmap_inflated` 的内容
- 前沿点检测

**默认值**: 0.05m ~ 3.0m

## 典型应用场景

### 场景 1: 忽略桌面物体（机器人从桌下通过）
```bash
# 只检测 0.05m ~ 0.80m 高度的障碍物
export OBSTACLE_MIN_Z=0.05
export OBSTACLE_MAX_Z=0.80
./run_gazebo_turtlebot.sh
```

### 场景 2: 检测台阶/矮墙
```bash
# 降低最小高度，确保台阶被检测到
export OBSTACLE_MIN_Z=0.02
export OBSTACLE_MAX_Z=2.5
./run_gazebo_turtlebot.sh
```

### 场景 3: 高大仓库环境
```bash
# 扩大检测范围以覆盖货架
export OCTOMAP_MAX_Z=4.0
export OBSTACLE_MAX_Z=3.5
./run_gazebo_turtlebot.sh
```

### 场景 4: 过滤掉地面反射噪点
```bash
# 提高最小高度，忽略地面附近的噪点
export OBSTACLE_MIN_Z=0.15
./run_gazebo_turtlebot.sh
```

## 调试技巧

### 1. 在 RViz 中查看点云分层
订阅话题 `/ydm/static_cloud_cam`，调整 PointCloud2 显示的颜色编码为 `Z Axis`，观察不同高度的点分布。

### 2. 查看 OctoMap 切片
在 RViz 中添加 `OccupancyGrid` 显示，订阅 `/projected_map`，可以看到 2D 投影后的障碍物分布。

### 3. 实时调整（无需重启整个系统）
```bash
# 仅重启 OctoMap 节点
rosnode kill /octomap_server
# 然后用新参数重启
roslaunch ydm_octomap_bridge octomap_from_ydm.launch pointcloud_min_z:=0.10 pointcloud_max_z:=2.5

# 仅重启 Costmap 构建器
rosnode kill /dynprob_grid_mapper
roslaunch ydm_octomap_bridge grid_mapping.launch obstacle_min_z:=0.10 obstacle_max_z:=2.5
```

## 常见问题

### Q1: 机器人认为前面有障碍物，但实际上是空的
**原因**: `OBSTACLE_MAX_Z` 设置过高，天花板/灯具被识别为障碍物
**解决**: 降低 `OBSTACLE_MAX_Z` 到合理高度（如 2.0m）

### Q2: 机器人撞到桌子边缘
**原因**: `OBSTACLE_MIN_Z` 设置过高，桌面边缘（约 0.7m）未被检测
**解决**: 确保 `OBSTACLE_MAX_Z >= 桌面高度 + 0.3m`

### Q3: Costmap 中有很多地面噪点
**原因**: `OBSTACLE_MIN_Z` 设置过低，地面反射被识别为障碍
**解决**: 提高 `OBSTACLE_MIN_Z` 到 0.10-0.15m

### Q4: 探索时找不到前沿点
**原因**: 高度过滤过于严格，未知区域的点被过滤掉了
**解决**: 
1. 检查 `OCTOMAP_MAX_Z` 是否覆盖了环境高度
2. 确保 `OBSTACLE_MAX_Z > OCTOMAP_MIN_Z`

## 参考值对照表

| 环境类型 | OCTOMAP_MIN_Z | OCTOMAP_MAX_Z | OBSTACLE_MIN_Z | OBSTACLE_MAX_Z |
|---------|---------------|---------------|----------------|----------------|
| 室内平地 | 0.10 | 2.0 | 0.10 | 2.5 |
| 有台阶 | 0.05 | 2.0 | 0.05 | 2.5 |
| 桌下导航 | 0.05 | 1.0 | 0.05 | 0.80 |
| 高大仓库 | 0.10 | 4.0 | 0.10 | 3.5 |
| 户外环境 | 0.15 | 3.0 | 0.15 | 2.5 |

---

**相关文件**:
- 配置参考: `config/height_filter.yaml`
- OctoMap Launch: `ros_ws/src/ydm_octomap_bridge/launch/octomap_from_ydm.launch`
- Costmap Launch: `ros_ws/src/ydm_octomap_bridge/launch/grid_mapping.launch`
- 源码实现: `ros_ws/src/ydm_octomap_bridge/src/dynprob_grid_mapper.cpp:187-188`
