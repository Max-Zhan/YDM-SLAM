# YDM-SLAM 动态概率集成 OctoMap/Costmap

本目录包含将 YDM-SLAM 的动态概率信息集成到 OctoMap 和 Costmap 的完整配置文件。

---

## 📂 文件说明

| 文件名 | 用途 |
|--------|------|
| `OCTOMAP_COSTMAP_INTEGRATION.md` | 详细集成指南（必读）|
| `octomap_server.launch` | OctoMap Server 启动文件 |
| `costmap_common_params.yaml` | Costmap 通用参数配置 |
| `global_costmap_params.yaml` | 全局 Costmap 配置 |
| `local_costmap_params.yaml` | 局部 Costmap 配置 |
| `dynprob_filter.py` | 动态概率过滤节点（Python）|
| `full_navigation.launch` | 完整导航栈启动文件 |

---

## 🚀 快速开始

### 1. 运行 YDM-SLAM（发布点云）

```bash
# Terminal 1
cd ~/DynamicSLAM/YOLOv8-ORBSLAM
export YDM_ROS=1
./run_dynamic.sh
```

### 2. 启动 OctoMap Server

```bash
# Terminal 2
source /opt/ros/noetic/setup.bash
roslaunch ros_ws/octomap_server.launch
```

### 3. 在 RViz 中可视化

```bash
# Terminal 3
rosrun rviz rviz
```

在 RViz 中添加：
- **MarkerArray** → Topic: `/ydm/octomap_occupied`
- **Map** → Topic: `/ydm/projected_map`
- **PointCloud2** → Topic: `/ydm/static_cloud_cam` (Color: RGBA)

---

## 🎨 语义点云 & 语义 OctoMap（ColorOcTree）

新增话题：`/ydm/static_semantic_cloud_cam`（仅静态 + 高置信语义点）

### 启动语义 OctoMap

```bash
# Terminal 2
source /opt/ros/noetic/setup.bash
roslaunch ros_ws/semantic_octomap_server.launch
```

### RViz 显示

- **PointCloud2** → `/ydm/static_semantic_cloud_cam`（Color: RGB/RGBA）
- **MarkerArray** → `/ydm/semantic_octomap_occupied`
- **Map** → `/ydm/semantic_projected_map`

### 语义阈值参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `YDM_SEM_CONF_TH` | 0.5 | 语义置信度阈值 | 
| `YDM_SEM_W_STATIC_MIN` | 0.5 | 静态权重下限（$w_{static}$） |

---

## 🎯 核心思想

### 动态概率编码

点云的 **alpha 通道** 存储动态概率：

```
alpha = 255 × (1 - p_dyn)

Examples:
  alpha = 0   → p_dyn = 1.0 (行人，100%动态)
  alpha = 128 → p_dyn = 0.5 (不确定)
  alpha = 255 → p_dyn = 0.0 (墙壁，100%静态)
```

### OctoMap 利用方式

1. **订阅静态点云** (`/ydm/static_cloud_cam`)
   - Alpha通道高（静态）的点 → 增加占据概率
   - Alpha通道低（动态）的点 → 已被过滤或权重降低

2. **可选：动态概率阈值过滤**
   - 使用 `dynprob_filter.py` 只保留 `p_dyn < 0.3` 的点
   - 进一步减少动态物体残留

3. **自由空间清除**
   - 订阅 `/ydm/free_space_cloud_cam`
   - 射线追踪清除深度前端的空间

### Costmap 利用方式

1. **静态点云** → `marking: true, clearing: true`
   - 标记为障碍物，用于路径规划

2. **动态点云** → `marking: false, clearing: true`
   - **不标记为障碍物**（避免将人识别为永久障碍）
   - 用于清除误检的旧动态物体

3. **自由空间** → `marking: false, clearing: true`
   - 强制清除，确保开阔区域可通行

---

## 🧪 测试脚本

使用提供的测试脚本快速验证集成：

```bash
./test_octomap_integration.sh
```

该脚本会：
1. 检查 ROS 环境
2. 验证话题是否发布
3. 启动 OctoMap Server
4. 提供 RViz 配置指导

---

## 📊 效果对比

### 未使用动态概率（传统SLAM）

```
OctoMap 中包含：
  ✅ 墙壁、桌子（静态）
  ❌ 行人残影（错误）
  ❌ 移动物体轨迹（错误）
```

### 使用动态概率（YDM-SLAM）

```
OctoMap 中包含：
  ✅ 墙壁、桌子（静态）
  ✅ 行人位置已清除（正确）
  ✅ 动态物体不留痕迹（正确）
```

---

## ⚙️ 参数调优

### OctoMap 参数

| 参数 | 推荐值 | 说明 |
|------|--------|------|
| `resolution` | 0.05 - 0.10 | 体素大小（米）|
| `sensor_model/hit` | 0.7 - 0.8 | 观测到障碍时增加占据概率 |
| `sensor_model/miss` | 0.3 - 0.4 | 射线路径上减少占据概率 |

### 动态概率阈值

| 参数 | 推荐值 | 说明 |
|------|--------|------|
| `YDM_DYNPROB_TAU_DROP` | 0.55 | 高于此值标记为动态 |
| `alpha_min` (filter) | 178 | 对应 p_dyn < 0.3 |

### Costmap 参数

| 参数 | 推荐值 | 说明 |
|------|--------|------|
| `update_frequency` | 2.0 - 5.0 | 更新频率（Hz）|
| `inflation_radius` | 0.3 - 0.5 | 障碍物膨胀半径（米）|

---

## 🐛 故障排查

### Q1: OctoMap 中仍然有行人残影

**原因**：静态点云中混入了动态点。

**解决**：
1. 启用动态概率过滤：`enable_dynprob_filter:=true`
2. 增大 `YDM_DYNPROB_TAU_DROP` 到 0.6 或 0.65
3. 检查 `/ydm/dynamic_cloud_cam` 是否正确发布

### Q2: OctoMap 更新太慢

**原因**：点云密度过高或更新频率过快。

**解决**：
1. 增大 `YDM_PCD_PIXEL_STRIDE` 从 2 到 4
2. 降低 OctoMap `update_frequency` 到 1.0
3. 使用体素滤波 (VoxelGrid)

### Q3: Costmap 将静态物体标记为动态

**原因**：配置错误或动态阈值过低。

**解决**：
1. 检查 `costmap_common_params.yaml` 中 `ydm_static` 的 `marking: true`
2. 降低 `YDM_DYNPROB_TAU_DROP` 到 0.5
3. 验证 alpha 通道编码是否正确

### Q4: RViz 中看不到点云

**原因**：话题未发布或坐标系不匹配。

**解决**：
1. 检查 `YDM_ROS=1` 是否设置
2. 运行 `rostopic list | grep ydm` 查看话题
3. 运行 `rosrun tf view_frames` 检查 TF 树
4. 确认 `frame_id` 与 YDM-SLAM 一致

---

## 📚 参考资料

- **详细集成指南**: [OCTOMAP_COSTMAP_INTEGRATION.md](./OCTOMAP_COSTMAP_INTEGRATION.md)
- **OctoMap Wiki**: http://wiki.ros.org/octomap_server
- **Costmap 2D**: http://wiki.ros.org/costmap_2d
- **Move Base**: http://wiki.ros.org/move_base

---

## 📝 TODO

- [ ] 添加 RViz 配置文件 (`full_navigation.rviz`)
- [ ] 封装 YDM-SLAM 为 ROS node
- [ ] 实现基于动态概率的自适应 sensor_model
- [ ] 添加 Gazebo 仿真示例

---

## 🤝 贡献

如果你有改进建议或发现问题，欢迎提交 Issue 或 Pull Request！

---

**Made with ❤️ by YDM-SLAM Team**
