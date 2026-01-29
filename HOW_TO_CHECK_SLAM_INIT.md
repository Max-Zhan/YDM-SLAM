# 如何检查 SLAM 初始化是否成功

## 快速检查命令

运行自动检查脚本：
```bash
./check_slam_init.sh
```

## 手动检查步骤

### 1. 检查 camera_pose 发布（最关键）

```bash
rostopic hz /ydm/camera_pose
```

**成功标志**:
- 显示频率约 **10 Hz**
- 如果显示 "no new messages" → SLAM 未初始化或 LOST

**查看位姿数据**:
```bash
rostopic echo /ydm/camera_pose
```

应该看到：
```yaml
header:
  frame_id: "map"
pose:
  position:
    x: 1.23  # 实际坐标
    y: -0.45
    z: 0.12
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
```

### 2. 检查点云发布

```bash
rostopic hz /ydm/static_cloud_cam
```

**成功标志**:
- 显示频率约 **0.5-2 Hz**（取决于关键帧频率）
- 点云发布说明 SLAM 正在建图

### 3. 检查 TF 树完整性

**检查 odom -> base_footprint**:
```bash
rosrun tf tf_echo odom base_footprint
```

应该看到：
```
At time 1234.567
- Translation: [x, y, z]
- Rotation: in Quaternion [x, y, z, w]
```

**检查 map -> odom**:
```bash
rosrun tf tf_echo map odom
```

**检查完整链 map -> base_footprint**:
```bash
rosrun tf tf_echo map base_footprint
```

### 4. 可视化 TF 树

```bash
rosrun tf view_frames
evince frames.pdf
```

**期望的 TF 树结构**:
```
map
 └─ odom
     └─ base_footprint
         └─ base_link
             ├─ camera frames
             └─ wheel links
```

### 5. 检查代价地图

```bash
rostopic hz /ydm/global_costmap_inflated
```

**成功标志**:
- 显示频率约 **1-5 Hz**

**查看地图内容**:
```bash
rostopic echo -n 1 /ydm/global_costmap_inflated | head -30
```

应该看到：
```yaml
header:
  frame_id: "map"
info:
  resolution: 0.1
  width: 800
  height: 800
data: [0, 0, 0, ...]  # 占据栅格数据
```

## 初始化成功的完整标志

✅ **所有以下条件都满足**:

1. **camera_pose 发布**: ~10 Hz
2. **点云发布**: ~0.5-2 Hz
3. **TF 树完整**: map -> odom -> base_footprint 全部存在
4. **代价地图发布**: ~1-5 Hz
5. **move_base 无错误**: 检查 `rostopic echo /move_base/status`

## 常见问题诊断

### 问题 1: camera_pose 不发布

**症状**:
```bash
rostopic hz /ydm/camera_pose
# 输出: no new messages
```

**原因**: SLAM 处于 LOST 状态或未初始化

**解决**:
1. 手动移动机器人:
   ```bash
   rosrun teleop_twist_keyboard teleop_twist_keyboard.py
   ```
2. 缓慢移动（前进/后退/旋转）
3. 观察 camera_pose 是否开始发布

### 问题 2: TF 树不完整

**症状**:
```bash
rosrun tf tf_echo map base_footprint
# 输出: Exception thrown: "map" does not exist
```

**原因**: odom TF 发布器未运行或 map_odom_tf_bridge 失败

**解决**:
1. 启动 odom TF 发布器:
   ```bash
   ./fix_odom_tf.sh
   ```
2. 等待 5-10 秒让 map_odom_tf_bridge 初始化
3. 重新检查 TF 树

### 问题 3: 点云不发布

**症状**:
```bash
rostopic hz /ydm/static_cloud_cam
# 输出: no new messages
```

**原因**:
- SLAM 未初始化
- 或者还没有生成关键帧

**解决**:
1. 确认 camera_pose 正在发布
2. 移动机器人触发关键帧生成
3. 等待几秒钟

### 问题 4: 代价地图不发布

**症状**:
```bash
rostopic hz /ydm/global_costmap_inflated
# 输出: no new messages
```

**原因**:
- dynprob_grid_mapper 未收到点云
- TF 树不完整

**解决**:
1. 检查点云是否发布
2. 检查 TF 树是否完整
3. 检查 dynprob_grid_mapper 日志:
   ```bash
   rosnode info /dynprob_grid_mapper
   ```

## 实时监控脚本

创建一个持续监控脚本：

```bash
#!/bin/bash
# monitor_slam.sh

while true; do
    clear
    echo "=== SLAM 状态监控 ==="
    echo ""

    echo "Camera Pose:"
    timeout 2 rostopic hz /ydm/camera_pose 2>&1 | grep "average rate" || echo "  ❌ 未发布"

    echo ""
    echo "Point Cloud:"
    timeout 2 rostopic hz /ydm/static_cloud_cam 2>&1 | grep "average rate" || echo "  ❌ 未发布"

    echo ""
    echo "Global Costmap:"
    timeout 2 rostopic hz /ydm/global_costmap_inflated 2>&1 | grep "average rate" || echo "  ❌ 未发布"

    echo ""
    echo "按 Ctrl+C 停止监控"

    sleep 3
done
```

使用方法：
```bash
chmod +x monitor_slam.sh
./monitor_slam.sh
```

## RViz 可视化检查

在 RViz 中添加以下显示：

1. **TF**: 显示坐标系
   - Add → TF
   - 应该看到 map, odom, base_footprint 等坐标系

2. **PointCloud2**: 显示点云
   - Add → PointCloud2
   - Topic: `/ydm/static_cloud_cam`
   - 应该看到环境的3D点云

3. **Map**: 显示代价地图
   - Add → Map
   - Topic: `/ydm/global_costmap_inflated`
   - 应该看到2D占据栅格地图

4. **Camera Pose**: 显示相机位姿
   - Add → Pose
   - Topic: `/ydm/camera_pose`
   - 应该看到相机位置和朝向

5. **Robot Model**: 显���机器人模型
   - Add → RobotModel
   - 应该看到机器人的3D模型

## 总结

**初始化成功的最简单判断**:

运行这个命令：
```bash
rostopic hz /ydm/camera_pose
```

如果显示 **~10 Hz**，说明 SLAM 已成功初始化！

然后检查 TF 树：
```bash
rosrun tf tf_echo map base_footprint
```

如果显示变换数据（不报错），说明系统完全就绪，可以开始导航！
