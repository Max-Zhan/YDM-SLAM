# OctoMap 墙体问题修复指南

## 问题描述

在 RViz 中看到 OctoMap 出现**紫色正方形墙体**，但实际环境中没有这个墙体。

## 根本原因

**地面点云被当作障碍物加入了 OctoMap**。

### 为什么会这样？

1. **YDM-SLAM 发布完整点云** - 包括地面、墙壁、天花板等所有可见表面
2. **OctoMap 没有高度过滤** - `pointcloud_min_z` 和 `pointcloud_max_z` 被注释掉了
3. **地面被识别为障碍物** - OctoMap 将地面的点云体素标记为占用（occupied）

### 为什么是正方形？

- RGB-D 相机的视野范围有限（通常 60-90 度）
- 地面点云形成一个扇形或矩形区域
- 在 OctoMap 的体素化表示中，看起来像一个正方形平面

## 解决方案

### 已应用的修复

修改了 `ros_ws/src/ydm_octomap_bridge/launch/octomap_from_ydm.launch`：

```xml
<!-- 之前 (被注释掉) -->
<!-- <param name="pointcloud_min_z" value="-1.0" /> -->
<!-- <param name="pointcloud_max_z" value=" 2.0" /> -->

<!-- 现在 (启用高度过滤) -->
<param name="pointcloud_min_z" value="0.05" />
<param name="pointcloud_max_z" value="2.0" />
```

### 参数说明

- **pointcloud_min_z = 0.05m**
  - 过滤掉地面及以下的点
  - 保留低矮障碍物（如台阶、门槛）
  - 在 map 坐标系中，z 轴向上，地面约为 z = 0

- **pointcloud_max_z = 2.0m**
  - 过滤掉天花板和过高的点
  - 减少噪声和无关障碍物
  - 适合室内导航（天花板通常 > 2.5m）

### 如何应用修复

**方法 1: 使用快速修复脚本**
```bash
./fix_octomap_walls.sh
```

**方法 2: 手动重启**
```bash
# 1. 杀死旧进程
rosnode kill -a

# 2. 清除旧的 OctoMap
rosservice call /octomap_server/reset

# 3. 重新启动
./run_gazebo_turtlebot.sh
```

## 验证修复

### 1. 检查参数是否生效

```bash
rosparam get /octomap_server/pointcloud_min_z
# 应该输出: 0.05

rosparam get /octomap_server/pointcloud_max_z
# 应该输出: 2.0
```

### 2. 运行诊断脚本

```bash
./diagnose_octomap_walls.sh
```

诊断脚本会检查：
- 点云高度分布
- OctoMap 参数设置
- TF 树完整性
- 地面点比例

### 3. 在 RViz 中观察

- **修复前**: 看到紫色正方形地面
- **修复后**: 地面消失，只保留墙壁和障碍物

## 其他可能的墙体来源

如果修复后仍然看到不存在的墙体，可能是：

### 1. 机器人自身

**症状**: 在机器人周围看到固定的障碍物
**原因**: 相机看到了机器人的底盘、轮子、支架等
**解决**: 需要添加机器人自身过滤（self-filter）

```bash
# 检查是否有机器人自身点云
rostopic echo -n 1 /ydm/static_cloud_cam | grep -A 100 "data:"
```

### 2. 动态物体残留

**症状**: 移动物体（人、箱子）离开后，墙体仍然存在
**原因**: 动态检测不够激进，部分动态点被标记为静态
**解决**: 调整动态滤波阈值

```bash
# 在 run_gazebo_turtlebot.sh 中降低阈值
export YDM_DYNPROB_TAU_DROP=0.50  # 从 0.55 降低到 0.50
```

### 3. 深度噪声

**症状**: 在反光表面、玻璃、黑色物体附近看到随机墙体
**原因**: RGB-D 相机在这些表面产生错误深度读数
**解决**:
- 增加 OctoMap 的 `filter_speckles` (已启用)
- 调整 `max_range` 限制传感器范围
- 在 YDM-SLAM 中增加深度有效性检查

```xml
<!-- 在 octomap_from_ydm.launch 中 -->
<param name="sensor_model/max_range" value="5.0" />  <!-- 限制到 5m -->
```

### 4. TF 变换错误

**症状**: 墙体位置不固定，或者出现在奇怪的位置
**原因**: map->camera 的 TF 变换不正确或跳动
**解决**: 检查 SLAM 定位质量

```bash
# 检查 TF 是否稳定
rosrun tf tf_echo map rgbd_camera_color_optical_frame

# 检查 SLAM 跟踪状态
rostopic echo /ydm/tracking_state
```

## 调整参数

### 如果过滤太激进（丢失低矮障碍物）

```xml
<param name="pointcloud_min_z" value="0.02" />  <!-- 降低到 2cm -->
```

### 如果过滤不够（仍然看到地面）

```xml
<param name="pointcloud_min_z" value="0.10" />  <!-- 提高到 10cm -->
```

### 如果需要检测更高的障碍物

```xml
<param name="pointcloud_max_z" value="3.0" />  <!-- 提高到 3m -->
```

## 高级：添加机器人自身过滤

如果需要过滤机器人自身，可以使用 `robot_self_filter` 包：

```xml
<!-- 在 octomap_from_ydm.launch 中添加 -->
<node pkg="robot_self_filter" type="self_filter" name="self_filter">
  <remap from="cloud_in" to="/ydm/static_cloud_cam" />
  <remap from="cloud_out" to="/ydm/static_cloud_filtered" />
  <param name="min_sensor_dist" value="0.05" />
  <rosparam command="load" file="$(find turtlebot3_description)/config/self_filter.yaml" />
</node>

<!-- 然后让 OctoMap 订阅过滤后的点云 -->
<remap from="cloud_in" to="/ydm/static_cloud_filtered" />
```

## 参考

- OctoMap 文档: http://octomap.github.io/
- ROS REP-103 (坐标系标准): https://www.ros.org/reps/rep-0103.html
- TurtleBot3 规格: https://emanual.robotis.com/docs/en/platform/turtlebot3/specifications/

## 故障排除

### 修复后没有效果

1. **确认已重启系统** - launch 文件修改需要重新启动节点
2. **检查参数** - 使用 `rosparam get` 确认参数已加载
3. **清除旧地图** - 使用 `rosservice call /octomap_server/reset`
4. **检查 TF 树** - 确认 map->camera 变换存在

### OctoMap 完全为空

1. **检查点云发布** - `rostopic hz /ydm/static_cloud_cam`
2. **检查 TF 树** - `rosrun tf view_frames`
3. **检查 OctoMap 日志** - 查看是否有错误信息
4. **调整高度范围** - 可能所有点都被过滤掉了

### 性能问题

如果 OctoMap 更新太慢：

```xml
<param name="resolution" value="0.15" />  <!-- 增大体素尺寸 -->
<param name="sensor_model/max_range" value="5.0" />  <!-- 减小范围 -->
```

在 `run_gazebo_turtlebot.sh` 中：

```bash
export YDM_PCD_PIXEL_STRIDE=4  # 增大点云下采样步长
```
