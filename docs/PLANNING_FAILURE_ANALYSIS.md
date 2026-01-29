# 规划失败问题 - 完整分析报告

## 系统架构理解

根据代码分析，你的系统架构如下：

### 全局规划器
- **类型**: `ydm_exploration_planner/YdmThetaStarPlanner` (自定义Theta*规划器)
- **配置文件**: `ros_ws/src/ydm_move_base_demo/launch/move_base_ydm_demo.launch`
- **关键参数**:
  - `unknown_ratio_max: 0.65` - 允许路径中未知区域的最大比例
  - `max_unk_run: 2.0` - 连续未知区域的最大长度
  - `unknown_total_max: 8.0` - 路径中未知区域的总长度

### 代价地图来源
- **全局代价地图**: `/ydm/global_costmap_inflated`
  - 由 `dynprob_grid_mapper` 节点发布
  - 坐标系: `map`
  - 分辨率: 0.1m
  - 尺寸: 800x800 (80m x 80m)
  - 发布频率: ~3 Hz ✅

- **局部代价地图**: `/ydm/local_costmap_inflated`
  - 由 `dynprob_grid_mapper` 节点发布
  - 坐标系: `odom`

### TF树结构（期望）
```
map (由 map_odom_tf_bridge 发布)
 └─ odom (由 odom_tf_publisher 发布)
     └─ base_footprint (由 Gazebo 发布)
         └─ base_link
             └─ camera frames
```

### 数据流
```
Gazebo → /odom 话题 → odom_tf_publisher → odom TF
SLAM → /ydm/camera_pose → map_odom_tf_bridge → map TF
SLAM → 点云 → dynprob_grid_mapper → 代价地图
代价地图 + TF → YdmThetaStarPlanner → 全局路径
```

## 当前问题诊断

### 问题链条

1. ❌ **odom -> base_footprint TF 不存在**
   - odom_tf_publisher 进程在运行 (PID: 366580)
   - 但 TF 变换不可用
   - 可能原因: TF 发布有问题或被覆盖

2. ❌ **camera_pose 未发布数据**
   - /orbslam3_rgbd 节点运行中
   - 话题存在但无数据
   - SLAM 可能失去跟踪 (LOST状态)

3. ❌ **map_odom_tf_bridge 无法工作**
   - 需要: camera_pose + odom->camera 变换
   - 两者都不可用

4. ❌ **map 帧不存在**
   - 导致全局规划器无法工作

5. ❌ **全局规划失败**
   - 错误: "Failed to find a valid plan"

### 根本原因

**SLAM 失去跟踪 (LOST)**

ORB-SLAM3 在以下情况会失去跟踪：
- 特征点不足
- 运动过快
- 场景变化太大
- 初始化失败

一旦 SLAM LOST：
- 停止发布 camera_pose
- 停止发布点云
- map_odom_tf_bridge 无法工作
- 整个导航系统崩溃

## 解决方案

### 方案 1: 重新初始化 SLAM（推荐）

1. **手动移动机器人**（使用键盘控制）:
   ```bash
   rosrun teleop_twist_keyboard teleop_twist_keyboard.py
   ```

2. **缓慢移动**，让 SLAM 重新初始化:
   - 慢速前进/后退
   - 轻微旋转
   - 观察 Pangolin 窗口（如果启用）

3. **监控 camera_pose**:
   ```bash
   rostopic hz /ydm/camera_pose
   ```
   应该看到 ~10 Hz 的发布频率

4. **验证 TF 树**:
   ```bash
   rosrun tf tf_echo map base_footprint
   ```
   应该看到正常的变换输出

### 方案 2: 重启整个系统

如果 SLAM 无法恢复：

1. **停止所有节点**:
   ```bash
   pkill -f orbslam3_rgbd
   pkill -f odom_tf_publisher
   # 或者 Ctrl+C 停止 run_gazebo_turtlebot.sh
   ```

2. **重新启动**:
   ```bash
   ./run_gazebo_turtlebot.sh
   ```

3. **在新终端启动 odom TF 发布器**:
   ```bash
   ./fix_odom_tf.sh
   ```

4. **手动移动机器人初始化 SLAM**

### 方案 3: 检查 odom TF 发布

odom_tf_publisher 在运行但 TF 不可用，可能的问题：

1. **检查是否有冲突的 TF 发布者**:
   ```bash
   rosrun tf tf_monitor
   ```

2. **重启 odom_tf_publisher**:
   ```bash
   pkill -f odom_tf_publisher
   ./fix_odom_tf.sh
   ```

3. **验证 TF 发布**:
   ```bash
   rostopic echo /tf | grep -A 5 "odom"
   ```

## 调试命令

### 检查 SLAM 状态
```bash
# 检查 camera_pose 是否发布
rostopic hz /ydm/camera_pose

# 检查点云是否发布
rostopic hz /ydm/static_cloud_cam

# 查看 SLAM 日志
rosnode info /orbslam3_rgbd
```

### 检查 TF 树
```bash
# 生成 TF 树图
rosrun tf view_frames
evince frames.pdf

# 检查特定变换
rosrun tf tf_echo map odom
rosrun tf tf_echo odom base_footprint
rosrun tf tf_echo odom rgbd_camera_color_optical_frame
```

### 检查代价地图
```bash
# 检查全局代价地图
rostopic echo -n 1 /ydm/global_costmap_inflated | head -30

# 在 RViz 中可视化
# 添加 Map display，topic: /ydm/global_costmap_inflated
```

### 检查规划器
```bash
# 查看规划器参数
rosparam get /move_base/YdmThetaStarPlanner

# 查看 move_base 状态
rostopic echo /move_base/status

# 查看全局路径
rostopic echo /move_base/YdmThetaStarPlanner/plan
```

## 预防措施

### 1. 确保 SLAM 稳定初始化

在 `run_gazebo_turtlebot.sh` 中：
- 增加初始化等待时间
- 添加 SLAM 健康检查
- 在启动导航前确认 camera_pose 发布

### 2. 添加 SLAM 监控

创建监控脚本检测 SLAM LOST：
```bash
#!/bin/bash
while true; do
    if ! timeout 2 rostopic echo -n 1 /ydm/camera_pose &>/dev/null; then
        echo "WARNING: SLAM LOST! Camera pose not publishing"
    fi
    sleep 5
done
```

### 3. 配置恢复行为

在 `move_base_ydm_demo.launch` 中：
- 当前 `recovery_behavior_enabled: false` (line 95)
- 考虑启用恢复行为，但调整参数避免过度旋转

### 4. 优化 SLAM 参数

在 `RealSense_D435i.yaml` 中：
- 调整 ORB 特征数量
- 调整跟踪阈值
- 启用 IMU 融合（如果可用）

## 下一步行动

1. ✅ 运行 `./diagnose_planning_failure.sh` 确认当前状态
2. ✅ 检查 SLAM 是否 LOST: `rostopic hz /ydm/camera_pose`
3. ⏳ 如果 LOST，手动移动机器人重新初始化
4. ⏳ 验证 TF 树完整性
5. ⏳ 重新设置导航目标

## 相关文件

- 诊断脚本: `diagnose_planning_failure.sh`
- 修复脚本: `fix_odom_tf.sh`
- TF 发布器: `odom_tf_publisher.py`
- 启动脚本: `run_gazebo_turtlebot.sh`
- 规划器配置: `ros_ws/src/ydm_move_base_demo/launch/move_base_ydm_demo.launch`
- TF 桥接: `ros_ws/src/ydm_octomap_bridge/src/map_odom_tf_bridge.cpp`
