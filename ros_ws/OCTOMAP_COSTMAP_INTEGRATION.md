# OctoMap & Costmap 动态概率集成指南

本文档说明如何配置 OctoMap 和 Costmap 以利用 YDM-SLAM 的动态概率信息，实现动态环境下的智能建图和导航。

---

## 📊 动态概率编码方式

YDM-SLAM 在点云的 **alpha 通道** 中编码动态概率：

```
alpha = 255 × (1 - p_dyn) = 255 × w_static

- alpha = 0   → p_dyn = 1.0 (完全动态，如行人)
- alpha = 128 → p_dyn = 0.5 (不确定)
- alpha = 255 → p_dyn = 0.0 (完全静态，如墙壁)
```

### 发布的 ROS 话题

| 话题名称                        | 类型                       | 用途                                  |
|--------------------------------|----------------------------|---------------------------------------|
| `/ydm/static_cloud_cam`        | sensor_msgs/PointCloud2    | 静态点（alpha编码置信度）             |
| `/ydm/dynamic_cloud_cam`       | sensor_msgs/PointCloud2    | 动态点（用于clearing，不marking）     |
| `/ydm/free_space_cloud_cam`    | sensor_msgs/PointCloud2    | 自由空间端点（强制clearing）          |
| `/ydm/static_cloud_map`        | sensor_msgs/PointCloud2    | 地图坐标系下的静态点（RViz可视化）    |
| `/ydm/dynamic_cloud_map`       | sensor_msgs/PointCloud2    | 地图坐标系下的动态点（RViz可视化）    |

---

## 🗺️ OctoMap 配置

### 方案1：基础配置（使用静态点云 + 自由空间）

**Launch 文件配置** (`octomap_server.launch`):

```xml
<launch>
  <node pkg="octomap_server" type="octomap_server_node" name="octomap_server">
    <!-- 点云输入：使用静态点云 -->
    <remap from="cloud_in" to="/ydm/static_cloud_cam"/>
    
    <!-- 传感器模型参数 -->
    <param name="sensor_model/max_range" value="6.0"/>
    <param name="sensor_model/hit" value="0.7"/>    <!-- 观测到障碍物时增加占据概率 -->
    <param name="sensor_model/miss" value="0.4"/>   <!-- 未观测到时减少占据概率 -->
    
    <!-- OctoMap 分辨率 -->
    <param name="resolution" value="0.10"/>  <!-- 10cm 体素 -->
    
    <!-- 坐标系 -->
    <param name="frame_id" value="map"/>
    <param name="sensor_frame_id" value="camera"/>
    
    <!-- 过滤参数 -->
    <param name="filter_ground" value="false"/>
    <param name="filter_speckles" value="true"/>
    
    <!-- 发布话题 -->
    <param name="latch" value="true"/>
    <remap from="occupied_cells_vis_array" to="/ydm/octomap_occupied"/>
    <remap from="free_cells_vis_array" to="/ydm/octomap_free"/>
  </node>
</launch>
```

### 方案2：高级配置（利用动态概率阈值过滤）

**核心思想**：使用 `pointcloud_to_laserscan` 或自定义节点，根据 alpha 通道过滤高动态概率的点。

**自定义过滤节点** (`dynprob_filter.py`):

```python
#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2

class DynProbFilter:
    def __init__(self):
        self.pub = rospy.Publisher('/ydm/static_filtered', PointCloud2, queue_size=1)
        self.sub = rospy.Subscriber('/ydm/static_cloud_cam', PointCloud2, self.callback)
        
        # 动态概率阈值：只保留 p_dyn < 0.3 的点（alpha > 178）
        self.alpha_min = int(255 * 0.7)  # 对应 p_dyn < 0.3
        
    def callback(self, msg):
        points_filtered = []
        for p in pc2.read_points(msg, skip_nans=True):
            x, y, z, rgb = p[0], p[1], p[2], p[3]
            
            # 提取 alpha 通道（假设 XYZRGBA 格式）
            a = (int(rgb) >> 24) & 0xFF
            
            if a >= self.alpha_min:
                points_filtered.append([x, y, z, rgb])
        
        if points_filtered:
            filtered_msg = pc2.create_cloud(msg.header, msg.fields, points_filtered)
            self.pub.publish(filtered_msg)

if __name__ == '__main__':
    rospy.init_node('dynprob_filter')
    DynProbFilter()
    rospy.spin()
```

**Launch 文件**：
```xml
<launch>
  <!-- 动态概率过滤 -->
  <node pkg="ydm_slam_ros" type="dynprob_filter.py" name="dynprob_filter"/>
  
  <!-- OctoMap 订阅过滤后的点云 -->
  <node pkg="octomap_server" type="octomap_server_node" name="octomap_server">
    <remap from="cloud_in" to="/ydm/static_filtered"/>
    <!-- 其他参数同方案1 -->
  </node>
</launch>
```

---

## 🧭 Costmap 配置 (move_base)

### Costmap 参数配置

**文件**: `costmap_common_params.yaml`

```yaml
obstacle_layer:
  enabled: true
  observation_sources: ydm_static ydm_dynamic ydm_free
  
  # 静态点云：用于标记障碍物
  ydm_static:
    sensor_frame: camera
    data_type: PointCloud2
    topic: /ydm/static_cloud_cam
    marking: true          # ✅ 标记为障碍物
    clearing: true         # ✅ 也用于清除
    obstacle_range: 5.0
    raytrace_range: 6.0
    min_obstacle_height: 0.1
    max_obstacle_height: 2.0
  
  # 动态点云：只用于清除，不标记
  ydm_dynamic:
    sensor_frame: camera
    data_type: PointCloud2
    topic: /ydm/dynamic_cloud_cam
    marking: false         # ❌ 不标记为障碍物（避免将人识别为永久障碍）
    clearing: true         # ✅ 清除误检的旧动态物体
    obstacle_range: 5.0
    raytrace_range: 6.0
  
  # 自由空间：强制清除
  ydm_free:
    sensor_frame: camera
    data_type: PointCloud2
    topic: /ydm/free_space_cloud_cam
    marking: false         # ❌ 不标记
    clearing: true         # ✅ 强制清除深度前端的空间
    obstacle_range: 5.0
    raytrace_range: 6.0

inflation_layer:
  enabled: true
  inflation_radius: 0.5
```

**Global Costmap** (`global_costmap_params.yaml`):
```yaml
global_costmap:
  global_frame: map
  robot_base_frame: base_link
  update_frequency: 2.0
  publish_frequency: 1.0
  static_map: false  # 不使用静态地图，完全依赖动态点云
  rolling_window: false
  width: 50.0
  height: 50.0
  resolution: 0.05
```

**Local Costmap** (`local_costmap_params.yaml`):
```yaml
local_costmap:
  global_frame: odom
  robot_base_frame: base_link
  update_frequency: 5.0
  publish_frequency: 2.0
  static_map: false
  rolling_window: true
  width: 10.0
  height: 10.0
  resolution: 0.05
```

---

## 🧪 高级用法：动态概率加权更新

### 自定义 OctoMap 更新逻辑

如需更精细的控制，可以修改 `octomap_server` 源码，在 `insertPointCloud` 中根据 alpha 通道调整更新权重：

```cpp
// 在 octomap_server/src/OctomapServer.cpp 中
void OctomapServer::insertPointCloud(const pcl::PointCloud<pcl::PointXYZRGBA>& cloud, 
                                      const octomap::point3d& sensor_origin) {
    for (const auto& p : cloud.points) {
        // 提取动态概率
        float w_static = p.a / 255.0f;
        float p_dyn = 1.0f - w_static;
        
        // 根据动态概率调整occupancy更新
        if (p_dyn > 0.7f) {
            // 高动态：降低hit概率，避免误建图
            tree_->updateNode(octomap::point3d(p.x, p.y, p.z), 
                              log_odds_hit * 0.3, true);
        } else if (p_dyn < 0.3f) {
            // 低动态：正常更新
            tree_->updateNode(octomap::point3d(p.x, p.y, p.z), 
                              log_odds_hit, true);
        } else {
            // 中等动态：部分更新
            tree_->updateNode(octomap::point3d(p.x, p.y, p.z), 
                              log_odds_hit * 0.6, true);
        }
    }
}
```

---

## 📈 实验建议

### 1. 验证动态概率传播

启动RViz查看点云颜色：
```bash
# Terminal 1: 运行YDM-SLAM
./run_dynamic.sh

# Terminal 2: 启动RViz
rosrun rviz rviz -d ydm_slam.rviz
```

在 RViz 中添加:
- **PointCloud2** → Topic: `/ydm/static_cloud_map`
  - Color Transformer: **RGBA** (应该看到静态点亮，动态点暗)
- **PointCloud2** → Topic: `/ydm/dynamic_cloud_map`
  - Color Transformer: **RGB8**

### 2. 调整动态阈值

修改 `run_dynamic.sh` 中的阈值：
```bash
export YDM_DYNPROB_TAU_DROP=0.55  # 增大 → 更多点被标记为动态
export YDM_DYN_CULL_MODE=soft     # soft模式保留所有点但标记概率
```

### 3. OctoMap 参数调优

| 参数                    | 建议值    | 说明                                |
|------------------------|----------|-------------------------------------|
| `resolution`           | 0.05-0.10| 分辨率：越小越精细，计算量越大      |
| `sensor_model/hit`     | 0.7-0.8  | 观测到障碍时的占据概率增量          |
| `sensor_model/miss`    | 0.3-0.4  | 射线追踪路径上的自由概率增量        |
| `sensor_model/max_range` | 5.0-6.0 | 传感器最大有效距离                  |

---

## 🛠️ 故障排查

### 问题1：OctoMap中仍然有大量动态物体残留

**原因**：静态点云中混入了高 p_dyn 的点。

**解决**：
1. 启用动态概率阈值过滤（见方案2）
2. 增大 `YDM_DYNPROB_TAU_DROP` 使动态剔除更激进
3. 检查 `/ydm/dynamic_cloud_cam` 是否正确发布

### 问题2：导航时机器人避开正常的静态物体

**原因**：Costmap将静态点云误标记为动态障碍。

**解决**：
1. 检查 `costmap_common_params.yaml` 中 `ydm_static` 的 `marking: true`
2. 降低 `YDM_DYNPROB_TAU_DROP`，减少误判
3. 增大 `min_obstacle_height` 过滤地面噪声

### 问题3：Costmap更新太慢

**原因**：点云密度过高或频率过快。

**解决**：
1. 增大 `YDM_PCD_PIXEL_STRIDE` (默认2，可改为4)
2. 降低 `update_frequency` 从5.0到2.0
3. 使用体素滤波 (VoxelGrid)

---

## 📚 参考资料

- OctoMap Wiki: http://wiki.ros.org/octomap_server
- Costmap 2D: http://wiki.ros.org/costmap_2d
- Move Base: http://wiki.ros.org/move_base
- 动态SLAM论文: [DynaSLAM](https://bertabescos.github.io/DynaSLAM/)

---

## 🚀 快速启动脚本

创建 `launch/ydm_navigation.launch`:

```xml
<launch>
  <!-- YDM-SLAM (手动运行 ./run_dynamic.sh，或封装为ROS node) -->
  
  <!-- OctoMap Server -->
  <include file="$(find ydm_slam_ros)/launch/octomap_server.launch"/>
  
  <!-- Move Base -->
  <node pkg="move_base" type="move_base" respawn="false" name="move_base" output="screen">
    <rosparam file="$(find ydm_slam_ros)/config/costmap_common_params.yaml" command="load" ns="global_costmap"/>
    <rosparam file="$(find ydm_slam_ros)/config/costmap_common_params.yaml" command="load" ns="local_costmap"/>
    <rosparam file="$(find ydm_slam_ros)/config/global_costmap_params.yaml" command="load"/>
    <rosparam file="$(find ydm_slam_ros)/config/local_costmap_params.yaml" command="load"/>
    <rosparam file="$(find ydm_slam_ros)/config/base_local_planner_params.yaml" command="load"/>
  </node>
  
  <!-- RViz -->
  <node pkg="rviz" type="rviz" name="rviz" args="-d $(find ydm_slam_ros)/rviz/navigation.rviz"/>
</launch>
```

启动命令：
```bash
# Terminal 1
./run_dynamic.sh

# Terminal 2
roslaunch ydm_slam_ros ydm_navigation.launch
```

---

## ✅ 总结

1. **动态概率已编码在点云 alpha 通道中**，无需额外传输
2. **OctoMap**: 使用 `static_cloud_cam` + `free_space_cloud_cam`，可选alpha过滤
3. **Costmap**: 静态点用于marking，动态点仅用于clearing
4. **高级优化**: 修改 octomap_server 源码实现概率加权更新

通过以上配置，OctoMap 和 Costmap 可以有效利用 YDM-SLAM 的动态概率信息，避免将行人/动物标记为永久障碍物，实现动态环境下的鲁棒导航。
