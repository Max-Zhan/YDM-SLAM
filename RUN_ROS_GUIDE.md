# run_ros.sh 使用指南

## 🚀 快速开始

### 方案1: 一键启动（推荐）

```bash
./run_ros.sh --with-slam
```

这会自动：
- ✅ 配置所有 YDM-SLAM 环境变量（动态概率、观测步长等）
- ✅ 启动 roscore（如果未运行）
- ✅ 后台启动 YDM-SLAM
- ✅ 启动 OctoMap Server
- ✅ 等待 TF 和点云发布
- ✅ 启动可视化（RViz或catkin workspace的launch文件）

**适用场景**: 演示、快速测试、懒人模式 😎

---

### 方案2: 分离启动（推荐调试）

```bash
# Terminal 1: 启动 YDM-SLAM
./run_dynamic.sh

# Terminal 2: 启动 ROS 可视化栈
./run_ros.sh
```

**适用场景**: 调试、需要观察 SLAM 输出、精细控制

---

### 方案3: 仅 OctoMap

```bash
# Terminal 1: SLAM
./run_dynamic.sh

# Terminal 2: 仅OctoMap（不启动move_base）
./run_ros.sh --octomap-only
```

**适用场景**: 只需要建图，不需要导航

---

## ⚙️ 配置选项

### 命令行参数

| 参数 | 说明 |
|------|------|
| `--with-slam` | 一键启动SLAM + ROS栈 |
| `--octomap-only` | 仅启动OctoMap（不启动move_base）|
| `--help` | 显示帮助信息 |

### 环境变量

| 变量 | 默认值 | 说明 |
|------|--------|------|
| `FRAME_ID` | map | 地图坐标系 |
| `ROBOT_BASE_FRAME` | camera | 机器人基座坐标系 |
| `WAIT_SECS` | 10 | 等待TF的超时时间（秒）|
| `DATASET_PATH` | TUM walking_xyz | 数据集路径（--with-slam模式）|
| `ASSOC_FILE` | 自动检测 | 关联文件路径 |

### 自定义数据集

```bash
DATASET_PATH=/path/to/your/dataset \
ASSOC_FILE=/path/to/associations.txt \
./run_ros.sh --with-slam
```

---

## 🎯 典型使用场景

### 场景1: TUM数据集演示

```bash
# 使用默认TUM数据集
./run_ros.sh --with-slam

# 使用其他TUM序列
DATASET_PATH=/home/max/Dataset/TUM/rgbd_dataset_freiburg3_sitting_xyz \
ASSOC_FILE=/home/max/Dataset/TUM/rgbd_dataset_freiburg3_sitting_xyz/associations.txt \
./run_ros.sh --with-slam
```

### 场景2: Bonn数据集

```bash
# Terminal 1: 使用 run_bonn.sh（配置已同步）
./run_bonn.sh /path/to/bonn/dataset

# Terminal 2: 启动ROS栈
./run_ros.sh
```

### 场景3: 调试动态概率

```bash
# Terminal 1: SLAM with debug
./run_dynamic.sh

# Terminal 2: 验证编码
./ros_ws/verify_dynprob_encoding.py

# Terminal 3: ROS可视化
./run_ros.sh
```

---

## 📊 查看效果

### RViz 配置

1. **OctoMap 占据体素**
   - Add → MarkerArray
   - Topic: `/ydm/octomap_occupied`

2. **静态点云**（查看动态概率编码）
   - Add → PointCloud2
   - Topic: `/ydm/static_cloud_cam`
   - Color Transformer: **RGBA**
   - 静态点亮（alpha高），动态点暗（alpha低）

3. **动态点云**（仅clearing）
   - Add → PointCloud2
   - Topic: `/ydm/dynamic_cloud_cam`
   - Color: 红色

4. **2D投影地图**（用于导航）
   - Add → Map
   - Topic: `/ydm/projected_map`

---

## 🐛 故障排查

### 问题1: "roscore not found"

```bash
source /opt/ros/noetic/setup.bash
./run_ros.sh
```

### 问题2: "Catkin overlay not found"

这不影响基础功能。如果需要 move_base demo：

```bash
cd ros_ws
catkin_make
source devel/setup.bash
cd ..
./run_ros.sh
```

### 问题3: "等待超时，未检测到TF"

**原因**: SLAM未启动或YDM_ROS=0

**解决**: 
```bash
# 检查SLAM是否运行
ps aux | grep rgbd_tum

# 检查话题
rostopic list | grep ydm

# 检查TF
rosrun tf view_frames
```

### 问题4: "数据集路径不存在"

修改环境变量或使用绝对路径：

```bash
DATASET_PATH=/your/actual/path ./run_ros.sh --with-slam
```

---

## 🔧 高级用法

### 修改动态概率阈值

编辑 `run_ros.sh` 中的环境变量配置：

```bash
export YDM_DYNPROB_TAU_DROP=0.55  # 改为0.6更严格剔除动态点
export YDM_OBS_STRIDE=2           # 改为1每帧观测（无滞后）
export YDM_REFINE_DILATE=7        # 改为9更大膨胀核
```

### 自定义OctoMap参数

编辑 `ros_ws/octomap_server.launch`：

```xml
<param name="resolution" value="0.05"/>  <!-- 5cm体素 -->
<param name="sensor_model/hit" value="0.8"/>  <!-- 更高置信度 -->
```

---

## 📚 相关文档

- [OCTOMAP_COSTMAP_INTEGRATION.md](ros_ws/OCTOMAP_COSTMAP_INTEGRATION.md) - 完整集成指南
- [OCTOMAP_INTEGRATION_SUMMARY.md](OCTOMAP_INTEGRATION_SUMMARY.md) - 实现总结
- [ros_ws/README.md](ros_ws/README.md) - ROS包说明

---

## ✅ 快速检查清单

启动前检查：
- [ ] ROS环境已source: `source /opt/ros/noetic/setup.bash`
- [ ] 已编译YDM-SLAM: `./build.sh`
- [ ] 数据集路径正确
- [ ] 词汇文件存在: `Vocabulary/ORBvoc.txt`

启动后检查：
- [ ] 能看到 `/ydm/static_cloud_cam` 话题
- [ ] RViz中点云正常显示
- [ ] OctoMap在动态更新
- [ ] 行人区域能自动清除

---

**Happy Mapping! 🗺️**
