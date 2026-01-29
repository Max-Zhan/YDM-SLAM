# 深度过滤配置总结

## 当前深度范围设置

**统一深度范围: 0.1m - 5.0m**

这个范围匹配 RealSense D435 相机在 Gazebo 中的配置。

## 配置位置

### 1. 相机硬件规格 (URDF)

**文件**: `ros_ws/src/dynamic_logistics_warehouse/urdf/turtlebot3_burger_rgbd.urdf.xacro`

```xml
<!-- Gazebo 传感器 -->
<clip>
  <near>0.1</near>
  <far>5.0</far>
</clip>

<!-- RealSense 插件 -->
<rangeMinDepth>0.1</rangeMinDepth>
<rangeMaxDepth>5.0</rangeMaxDepth>
<pointCloudCutoff>0.1</pointCloudCutoff>
<pointCloudCutoffMax>5.0</pointCloudCutoffMax>
```

**作用**: 定义相机能够测量的物理深度范围

### 2. OctoMap 深度过滤

**文件**: `ros_ws/src/ydm_octomap_bridge/launch/octomap_from_ydm.launch`

```xml
<arg name="max_range" default="5.0" />
```

**作用**:
- 限制 OctoMap 只接受 5m 以内的点云
- 超过 5m 的点不会被加入地图
- 减少远距离噪声和虚假障碍物

### 3. SLAM 点云生成

**文件**: `src/PointCloudMapping.cc`

```cpp
float minDepth = 0.1f;  // 最小深度
float maxDepth = 5.0f;  // 最大深度
```

**环境变量覆盖**:
```bash
export YDM_PCD_MIN_DEPTH=0.1
export YDM_PCD_MAX_DEPTH=5.0
```

**作用**:
- 生成点云时过滤深度范围
- 只发布 0.1m - 5.0m 范围内的点
- 可通过环境变量动态调整

### 4. 动态检测深度范围

**文件**: `src/Tracking.cc`

```cpp
const float kDepthMin = 0.1f;
const float kDepthMax = 5.0f;
```

**作用**:
- 动态物体检测时的深度有效性检查
- 超出范围的深度值被视为无效
- 提高动态检测的可靠性

### 5. 启动脚本配置

**文件**: `run_gazebo_turtlebot.sh`

```bash
export YDM_PCD_MIN_DEPTH=${YDM_PCD_MIN_DEPTH:-0.1}
export YDM_PCD_MAX_DEPTH=${YDM_PCD_MAX_DEPTH:-5.0}
```

**作用**:
- 统一设置深度范围
- 允许用户通过环境变量覆盖
- 确保所有组件使用一致的深度范围

## 为什么选择 0.1m - 5.0m？

1. **匹配相机规格**: RealSense D435 在 Gazebo 中配置为 0.1m - 5.0m
2. **室内导航**: 5m 范围足够覆盖大多数室内场景
3. **减少噪声**: 限制范围可以过滤掉远距离的无效深度读数
4. **性能优化**: 较小的范围减少点云数量，提高处理速度
5. **避免虚假障碍物**: 远距离深度数据通常不可靠

## 如何调整深度范围

### 临时调整 (不修改代码)

```bash
# 设置环境变量后启动
YDM_PCD_MIN_DEPTH=0.2 YDM_PCD_MAX_DEPTH=8.0 ./run_gazebo_turtlebot.sh
```

### 永久调整

1. **修改 URDF** (需要重启 Gazebo):
   ```bash
   vim ros_ws/src/dynamic_logistics_warehouse/urdf/turtlebot3_burger_rgbd.urdf.xacro
   # 修改 <far>5.0</far> 和 <rangeMaxDepth>5.0</rangeMaxDepth>
   ```

2. **修改 OctoMap**:
   ```bash
   vim ros_ws/src/ydm_octomap_bridge/launch/octomap_from_ydm.launch
   # 修改 <arg name="max_range" default="5.0" />
   ```

3. **修改代码** (需要重新编译):
   ```bash
   vim src/PointCloudMapping.cc
   # 修改 float maxDepth = 5.0f;

   vim src/Tracking.cc
   # 修改 const float kDepthMax = 5.0f;

   ./build.sh rgbd
   ```

4. **修改启动脚本**:
   ```bash
   vim run_gazebo_turtlebot.sh
   # 修改 export YDM_PCD_MAX_DEPTH=${YDM_PCD_MAX_DEPTH:-5.0}
   ```

## 常见场景的推荐设置

### 小型室内环境 (仓库、办公室)
```bash
YDM_PCD_MIN_DEPTH=0.1
YDM_PCD_MAX_DEPTH=5.0
```
- 5m 范围足够
- 减少噪声
- 更快的处理速度

### 大型室内环境 (大厅、展厅)
```bash
YDM_PCD_MIN_DEPTH=0.1
YDM_PCD_MAX_DEPTH=8.0
```
- 需要更大的感知范围
- 注意可能增加噪声

### 近距离操作 (抓取、精细导航)
```bash
YDM_PCD_MIN_DEPTH=0.1
YDM_PCD_MAX_DEPTH=3.0
```
- 只关注近距离障碍物
- 更高的精度
- 更少的计算量

### 户外或开放空间
```bash
YDM_PCD_MIN_DEPTH=0.2
YDM_PCD_MAX_DEPTH=10.0
```
- 需要更大的范围
- 注意 RGB-D 相机在户外性能下降

## 验证深度过滤

### 1. 检查点云范围

```bash
# 订阅点云并检查深度分布
rostopic echo /ydm/static_cloud_cam | grep -A 3 "z:"
```

### 2. 检查 OctoMap 参数

```bash
rosparam get /octomap_server/sensor_model/max_range
# 应该输出: 5.0
```

### 3. 检查环境变量

```bash
echo $YDM_PCD_MIN_DEPTH  # 应该输出: 0.1
echo $YDM_PCD_MAX_DEPTH  # 应该输出: 5.0
```

### 4. 观察 RViz

- 点云应该只显示 5m 以内的点
- OctoMap 不应该有超过 5m 的障碍物
- 远距离的墙壁/物体应该被过滤掉

## 故障排除

### 问题: 点云包含超过 5m 的点

**原因**: 环境变量没有生效或代码没有重新编译

**解决**:
```bash
./apply_depth_filter.sh  # 重新编译
./run_gazebo_turtlebot.sh  # 重新启动
```

### 问题: 点云太少或为空

**原因**: 深度范围设置太严格

**解决**:
```bash
# 临时放宽范围
YDM_PCD_MIN_DEPTH=0.05 YDM_PCD_MAX_DEPTH=8.0 ./run_gazebo_turtlebot.sh
```

### 问题: OctoMap 仍然有远距离障碍物

**原因**: OctoMap 的 max_range 没有生效

**解决**:
```bash
# 检查参数
rosparam get /octomap_server/sensor_model/max_range

# 如果不是 5.0，手动设置
rosparam set /octomap_server/sensor_model/max_range 5.0

# 清除旧地图
rosservice call /octomap_server/reset
```

## 性能影响

### 深度范围对性能的影响

| 深度范围 | 点云数量 | 处理速度 | 地图质量 | 推荐场景 |
|---------|---------|---------|---------|---------|
| 0.1-3m  | 少      | 快      | 高精度  | 近距离操作 |
| 0.1-5m  | 中等    | 中等    | 平衡    | 室内导航 (推荐) |
| 0.1-8m  | 多      | 慢      | 可能有噪声 | 大型空间 |
| 0.1-10m | 很多    | 很慢    | 噪声多  | 不推荐 |

### 优化建议

1. **根据环境调整**: 不要盲目增大范围
2. **使用点云下采样**: `YDM_PCD_PIXEL_STRIDE=2` 或更大
3. **限制 OctoMap 更新频率**: 降低 `update_frequency`
4. **使用体素滤波**: 在 PointCloudMapping 中已启用

## 参考

- RealSense D435 规格: https://www.intelrealsense.com/depth-camera-d435/
- OctoMap 文档: http://octomap.github.io/
- ORB-SLAM3 深度处理: https://github.com/UZ-SLAMLab/ORB_SLAM3
