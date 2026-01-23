# ✅ run_ros.sh 更新完成

## 📋 更新内容

已成功将 `run_ros.sh` 升级为功能完整的一键启动脚本，集成了动态概率OctoMap/Costmap支持。

### 🎯 新增功能

1. **一键启动模式** (`--with-slam`)
   - 自动配置所有YDM-SLAM环境变量（与run_dynamic.sh同步）
   - 后台启动YDM-SLAM
   - 自动启动roscore（如果未运行）
   - 等待TF和点云发布
   - 启动OctoMap/ROS可视化栈

2. **独立OctoMap模式** (`--octomap-only`)
   - 仅启动OctoMap Server
   - 不启动move_base（适合只建图场景）

3. **兼容原有功能**
   - 默认行为保持不变（仅启动ROS栈）
   - 兼容catkin workspace的ydm_octomap_bridge包
   - 降级支持：如果catkin包不存在，使用ros_ws/octomap_server.launch

4. **智能环境检查**
   - 自动检测并启动roscore
   - 检测catkin workspace并source
   - 等待SLAM TF和点云话题发布
   - 提供详细的故障提示

---

## 🚀 使用方法

### 方案A: 一键启动（最简单）

```bash
./run_ros.sh --with-slam
```

**适合**: 演示、快速测试、首次使用

---

### 方案B: 分离启动（推荐调试）

```bash
# Terminal 1
./run_dynamic.sh

# Terminal 2
./run_ros.sh
```

**适合**: 开发调试、需要观察SLAM日志

---

### 方案C: 自定义数据集

```bash
DATASET_PATH=/path/to/dataset \
ASSOC_FILE=/path/to/associations.txt \
./run_ros.sh --with-slam
```

**适合**: 使用自己的数据集

---

## 🔧 配置同步

`run_ros.sh` 的环境变量配置已与 `run_dynamic.sh` 完全同步：

| 配置项 | 值 | 说明 |
|--------|---|------|
| `YDM_OBS_STRIDE` | 2 | 观测步长（减少滞后）|
| `YDM_OBS_WARMUP_FRAMES` | 30 | 初始化预热帧数 |
| `YDM_REFINE_DILATE` | 7 | 动态掩码膨胀（减少边缘泄露）|
| `YDM_RESIDUAL_MAX_REUSE` | 1 | 残差复用次数（减少滞后）|
| `YDM_DYNPROB_TAU_DROP` | 0.55 | 动态剔除阈值 |
| `YDM_ROS` | 1 | 启用ROS发布 |
| `YDM_ROS_TRANSFORM_MODE` | CAMERA_OPTICAL | 坐标转换模式 |

**注意**: 修改任一脚本的配置时，建议同步修改另一个脚本以保持一致性。

---

## 📁 相关文件

| 文件 | 说明 |
|------|------|
| `run_ros.sh` | **主启动脚本**（已更新）|
| `RUN_ROS_GUIDE.md` | 详细使用指南 |
| `run_dynamic.sh` | 仅SLAM启动（配置已同步）|
| `ros_ws/octomap_server.launch` | OctoMap配置 |
| `ros_ws/OCTOMAP_COSTMAP_INTEGRATION.md` | 集成技术文档 |
| `OCTOMAP_INTEGRATION_SUMMARY.md` | 实现总结 |

---

## 🧪 快速验证

### 1. 检查脚本可执行性

```bash
./run_ros.sh --help
```

应输出帮助信息。

### 2. 测试一键启动（无实际运行）

```bash
# 模拟启动（Ctrl+C中断，不等实际运行）
./run_ros.sh --with-slam
```

应看到：
- ✅ 配置YDM-SLAM环境变量
- ✅ Source ROS环境
- ✅ 检查/启动roscore
- ✅ 启动SLAM（后台）
- ⏳ 等待TF和点云...

### 3. 完整测试（需要数据集）

```bash
# 确保数据集路径正确
DATASET_PATH=/home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz \
./run_ros.sh --with-slam

# 在另一终端观察话题
rostopic list | grep ydm

# 查看OctoMap
# 在RViz中添加: MarkerArray → /ydm/octomap_occupied
```

---

## 🎯 预期效果

### 启动成功标志

```
[run_ros] 配置YDM-SLAM环境变量...
[run_ros] ✅ YDM-SLAM 环境变量已配置
[run_ros] ✅ roscore 已启动 (PID: 12345)
[run_ros] ✅ Catkin workspace sourced
[run_ros] 启动 YDM-SLAM（后台运行）...
[run_ros] ✅ YDM-SLAM 已启动 (PID: 12346)
[run_ros] 等待 SLAM TF (map -> camera) 和 /ydm/static_cloud_cam ...
[run_ros] ✅ 检测到 /ydm/static_cloud_cam 和 TF (map -> camera)
[run_ros] 启动 OctoMap Server...
```

### ROS话题清单

```bash
$ rostopic list | grep ydm
/ydm/camera_pose
/ydm/dynamic_cloud_cam
/ydm/dynamic_cloud_map
/ydm/free_space_cloud_cam
/ydm/octomap_binary
/ydm/octomap_full
/ydm/octomap_free
/ydm/octomap_occupied
/ydm/projected_map
/ydm/static_cloud_cam
/ydm/static_cloud_map
```

### OctoMap效果

- ✅ 静态结构（墙壁、桌子）正确建图
- ✅ 动态物体（行人）不留残影
- ✅ 行人通过的区域自动清除
- ✅ alpha通道正确编码动态概率

---

## 📊 与原版对比

| 功能 | 原版 run_ros.sh | 新版 run_ros.sh |
|------|----------------|----------------|
| 启动方式 | 仅ROS栈 | 支持一键启动 |
| 环境配置 | 无 | 完整YDM配置 |
| SLAM启动 | ❌ 需手动 | ✅ 自动后台启动 |
| roscore检测 | ❌ | ✅ 自动启动 |
| 降级支持 | 依赖catkin | ✅ 支持独立launch |
| 帮助信息 | ❌ | ✅ --help |
| 中文提示 | ❌ | ✅ |

---

## 🐛 已知限制

1. **数据集路径硬编码**
   - 默认使用 TUM walking_xyz
   - 通过环境变量 `DATASET_PATH` 可修改

2. **后台运行日志**
   - SLAM在后台运行，日志不可见
   - 建议调试时使用分离启动模式

3. **catkin workspace依赖**
   - 如果有 `ydm_octomap_bridge` 包会优先使用
   - 否则降级到 `ros_ws/octomap_server.launch`
   - 两种模式都能正常工作

---

## 🔮 未来改进方向

- [ ] 添加日志重定向（后台SLAM日志保存到文件）
- [ ] 支持在线选择数据集（交互式菜单）
- [ ] 集成 RViz 自动配置（加载预设rviz文件）
- [ ] 支持多数据集连续运行（批量测试）
- [ ] 添加性能监控（CPU/内存/话题频率）

---

## ✅ 总结

`run_ros.sh` 现已成为功能完整的一键启动脚本：

- ✅ **易用性**: 一条命令启动整个系统
- ✅ **灵活性**: 支持三种启动模式
- ✅ **鲁棒性**: 自动检测和降级支持
- ✅ **一致性**: 配置与 run_dynamic.sh 同步
- ✅ **文档化**: 完整的帮助和使用指南

**推荐用法**: `./run_ros.sh --with-slam` 🚀
