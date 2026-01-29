# AWS Small House World 实验指南

## 概述

已为您配置好在AWS RoboMaker Small House World中使用TurtleBot3 + RealSense D435进行YDM-SLAM实验的完整环境。

## 文件结构

```
YOLOv8-ORBSLAM/
├── ros_ws/src/aws-robomaker-small-house-world/
│   ├── launch/small_house_turtlebot_realsense.launch  # 新增：带RealSense的TurtleBot launch文件
│   ├── worlds/small_house.world                        # Small House世界文件
│   └── models/                                         # 房屋模型资源
├── launch_small_house.sh                               # 仅启动Gazebo
└── run_small_house_experiment.sh                       # 完整实验（Gazebo + SLAM + 导航）
```

## 快速开始

### 方法1: 完整实验（推荐）

一键启动Gazebo + YDM-SLAM + 导航系统：

```bash
./run_small_house_experiment.sh
```

这将自动：
1. 启动Gazebo with Small House World
2. 生成带RealSense的TurtleBot3
3. 启动YDM-SLAM
4. 启动OctoMap和导航栈
5. 打开RViz可视化

### 方法2: 分步启动

**终端1 - 启动Gazebo**:
```bash
./launch_small_house.sh
```

**终端2 - 启动YDM-SLAM**:
```bash
# 使用配置文件
source config/load_ydm_config.sh gazebo

# 运行SLAM
./Examples/ROS/rgbd_ros \
    Vocabulary/ORBvoc.txt \
    Examples/RGB-D/RealSense_D435i.yaml \
    _rgb_topic:=/realsense_gazebo_plugin/camera/color/image_raw \
    _depth_topic:=/realsense_gazebo_plugin/camera/depth/image_raw
```

**终端3 - 启动导航（可选）**:
```bash
roslaunch ydm_octomap_bridge ydm_all_in_one.launch
```

## 环境特点

### AWS Small House World

- **类型**: 住宅环境
- **面积**: 约100平方米
- **房间**: 客厅、卧室、厨房、浴室、阳台
- **家具**: 沙发、床、桌椅、电视、冰箱等
- **特点**:
  - 真实的家居场景
  - 多个房间和走廊
  - 适合室内导航和SLAM测试
  - 比TurtleBot3 World更复杂

### 机器人配置

- **机器人**: TurtleBot3 Burger (默认)
- **传感器**: RealSense D435 RGB-D相机
- **相机位置**:
  - X: 0.1m (前方10cm)
  - Y: 0.0m (中心)
  - Z: 0.2m (高度20cm)
- **相机话题**:
  - RGB: `/realsense_gazebo_plugin/camera/color/image_raw`
  - Depth: `/realsense_gazebo_plugin/camera/depth/image_raw`

## 配置选项

### 更改TurtleBot模型

```bash
# Burger (默认，小型)
export TURTLEBOT3_MODEL=burger
./run_small_house_experiment.sh

# Waffle (中型，更稳定)
export TURTLEBOT3_MODEL=waffle
./run_small_house_experiment.sh

# Waffle Pi (大型，带更多传感器)
export TURTLEBOT3_MODEL=waffle_pi
./run_small_house_experiment.sh
```

### 更改初始位置

编辑 `run_small_house_experiment.sh` 或直接指定：

```bash
roslaunch aws_robomaker_small_house_world small_house_turtlebot_realsense.launch \
    x_pos:=2.0 \
    y_pos:=1.0 \
    z_pos:=0.01 \
    yaw:=1.57  # 90度
```

### 禁用导航系统

```bash
ENABLE_OCTOMAP=0 ./run_small_house_experiment.sh
```

## 实验建议

### 1. SLAM初始化

- 启动后，机器人需要移动才能初始化SLAM
- 建议先原地旋转360度
- 使用键盘控制或发送速度命令：

```bash
# 原地旋转
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist \
    '{linear: {x: 0.0}, angular: {z: 0.3}}'

# 停止
rostopic pub -1 /cmd_vel geometry_msgs/Twist \
    '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

### 2. 探索策略

Small House有多个房间，建议按以下顺序探索：

1. **客厅** (起始位置) - 开阔空间，适合初始化
2. **走廊** - 连接各个房间
3. **厨房** - 有较多家具和障碍物
4. **卧室** - 测试狭窄空间导航
5. **浴室** - 最小的房间
6. **阳台** - 半开放空间

### 3. 性能优化

如果遇到性能问题：

```bash
# 降低动态检测频率
export YDM_OBS_STRIDE=5

# 禁用可视化
export YDM_VIEW_DEBUG=0

# 增加点云步长
export YDM_PCD_PIXEL_STRIDE=4

# 然后运行
./run_small_house_experiment.sh
```

### 4. 调试技巧

**检查相机数据**:
```bash
# 查看RGB图像
rosrun image_view image_view image:=/realsense_gazebo_plugin/camera/color/image_raw

# 查看深度图像
rosrun image_view image_view image:=/realsense_gazebo_plugin/camera/depth/image_raw
```

**检查TF树**:
```bash
rosrun tf view_frames
evince frames.pdf
```

**检查点云**:
```bash
# 查看点云发布频率
rostopic hz /ydm/static_cloud_cam

# 在RViz中可视化
# Add -> PointCloud2 -> Topic: /ydm/static_cloud_cam
```

## 常见问题

### Q1: Gazebo启动后没有机器人

**解决**:
```bash
# 检查TurtleBot3模型是否设置
echo $TURTLEBOT3_MODEL

# 如果未设置
export TURTLEBOT3_MODEL=burger

# 检查TurtleBot3包是否安装
rospack find turtlebot3_description
```

### Q2: 相机话题没有数据

**解决**:
```bash
# 检查话题列表
rostopic list | grep realsense

# 检查RealSense插件是否加载
rosnode list | grep realsense

# 重新编译workspace
cd ros_ws
catkin_make
source devel/setup.bash
```

### Q3: SLAM无法初始化

**解决**:
- 确保机器人在移动（SLAM需要运动才能初始化）
- 检查相机数据是否正常
- 查看SLAM日志输出
- 尝试在更开阔的区域（客厅）初始化

### Q4: 导航规划失败

**解决**:
- 等待SLAM建立足够的地图
- 检查costmap是否正常（参考之前的诊断）
- 调整规划器参数（参考THETASTAR_DIAGNOSIS.md）

## 与TurtleBot3 World的对比

| 特性 | TurtleBot3 World | AWS Small House |
|------|------------------|-----------------|
| 环境类型 | 简单测试场景 | 真实住宅 |
| 复杂度 | ⭐⭐ | ⭐⭐⭐⭐ |
| 房间数量 | 1个开放空间 | 5个房间 |
| 障碍物 | 简单几何体 | 真实家具 |
| 适合场景 | 算法测试 | 实际应用验证 |
| SLAM难度 | 简单 | 中等 |
| 导航难度 | 简单 | 较难 |

## 实验记录建议

建议记录以下数据：

1. **SLAM性能**:
   - 初始化时间
   - 关键帧数量
   - 地图覆盖率
   - 跟踪丢失次数

2. **导航性能**:
   - 规划成功率
   - 平均规划时间
   - 路径长度
   - 碰撞次数

3. **动态检测**:
   - 检测准确率（如果添加动态物体）
   - 误检率
   - 处理时间

## 下一步

1. **添加动态物体**: 在world文件中添加移动的人或物体
2. **多机器人**: 添加多个TurtleBot进行协同SLAM
3. **自定义场景**: 修改房屋布局或添加新房间
4. **性能基准测试**: 与其他SLAM系统对比

## 相关文档

- [CLAUDE.md](CLAUDE.md) - YDM-SLAM完整文档
- [CONFIG_MANAGEMENT.md](CONFIG_MANAGEMENT.md) - 配置管理指南
- [THETASTAR_DIAGNOSIS.md](THETASTAR_DIAGNOSIS.md) - 规划器诊断
- [AWS Small House World README](ros_ws/src/aws-robomaker-small-house-world/README.md) - 原始文档
