# YDM-SLAM Gazebo TurtleBot 使用指南

## 🚀 快速启动

### 方法1: 使用Shell脚本（推荐用于测试）

```bash
# 1. 启动Gazebo和TurtleBot（在另一终端）
roslaunch turtlebot3_gazebo turtlebot3_world.launch

# 2. 运行YDM-SLAM + OctoMap + 键盘控制
cd ~/DynamicSLAM/YOLOv8-ORBSLAM
./run_gazebo_turtlebot.sh
```

### 方法2: 使用ROS Launch（推荐用于开发）

```bash
# 1. 启动Gazebo和TurtleBot
roslaunch turtlebot3_gazebo turtlebot3_world.launch

# 2. 启动完整SLAM栈
roslaunch ros_ws/turtlebot_slam.launch
```

---

## 📋 启动步骤详解

### 准备工作

1. **确认Gazebo相机话题**
   ```bash
   rostopic list | grep rgbd_camera
   # 应该看到:
   #   /rgbd_camera/rgb/image_raw
   #   /rgbd_camera/depth/image_raw
   ```

2. **检查相机发布频率**
   ```bash
   rostopic hz /rgbd_camera/rgb/image_raw
   ```

### Shell脚本启动 (run_gazebo_turtlebot.sh)

**默认启动（所有功能）**：
```bash
./run_gazebo_turtlebot.sh
```

这会启动：
1. ✅ **YDM-SLAM** (后台运行，订阅Gazebo相机)
2. ✅ **OctoMap + move_base + RViz** (自动打开，完整可视化)
3. ✅ **键盘控制** (新终端，使用i/j/k/l控制)

**自定义启动**：
```bash
# 只运行SLAM，不启动OctoMap和RViz
ENABLE_OCTOMAP=0 ./run_gazebo_turtlebot.sh

# 只运行SLAM，不启动键盘控制
ENABLE_KEYBOARD=0 ./run_gazebo_turtlebot.sh

# 自定义话题
RGB_TOPIC=/my_camera/rgb/image DEPTH_TOPIC=/my_camera/depth/image ./run_gazebo_turtlebot.sh
```

**启动后会看到**：
```
========================================
YDM-SLAM Gazebo TurtleBot Configuration
========================================
RGB Topic:   /rgbd_camera/rgb/image_raw
Depth Topic: /rgbd_camera/depth/image_raw
...

启动 YDM-SLAM (后台运行)...
✅ YDM-SLAM 已启动 (PID: 12345)

=========================================
启动 ROS 可视化栈:
  • OctoMap Server
  • move_base (导航)
  • RViz (可视化)
=========================================

# RViz 窗口会自动打开，显示：
#   - OctoMap 3D地图
#   - 动态/静态点云
#   - 机器人轨迹
#   - Costmap 导航层
```

---

## 🎨 RViz 可视化配置

脚本会自动启动RViz，使用`ydm_octomap_bridge`包的预配置文件。

### 主要显示内容

1. **OctoMap 3D地图**
   - Topic: `/octomap_full` (完整体素地图)
   - 绿色：已占据空间
   - 透明：自由空间

2. **点云图层**
   - `/ydm/static_cloud_cam`: 静态点云（高置信度）
   - `/ydm/dynamic_cloud_cam`: 动态点云（行人/物体）
   - `/ydm/free_space_cloud_cam`: 自由空间点云

3. **导航可视化**
   - `/move_base/global_costmap/costmap`: 全局代价地图
   - `/move_base/local_costmap/costmap`: 局部代价地图
   - `/move_base/DWAPlannerROS/global_plan`: 全局路径
   - `/move_base/DWAPlannerROS/local_plan`: 局部路径

4. **TF变换树**
   - `map → camera`: SLAM估计的位姿
   - `camera → camera_optical`: 光学坐标系

### 自定义RViz配置

如需修改显示内容，编辑：
```bash
ros_ws/src/ydm_octomap_bridge/rviz/ydm_all_in_one.rviz
```

或在RViz中调整后保存：
- `File → Save Config As...` 保存当前布局
- 修改`run_gazebo_turtlebot.sh`中的 `--rviz-config` 参数指向你的配置

### Launch文件启动

**基础启动**：
```bash
roslaunch ros_ws/turtlebot_slam.launch
```

**自定义参数**：
```bash
roslaunch ros_ws/turtlebot_slam.launch \
  rgb_topic:=/my_camera/rgb/image \
  depth_topic:=/my_camera/depth/image \
  enable_octomap:=true \
  enable_costmap:=false \
  enable_keyboard:=true \
  enable_rviz:=true
```

---

## 🎮 控制TurtleBot

使用键盘控制（在键盘控制窗口中）：

```
控制键:
  u    i    o
  j    k    l
  m    ,    .

i/k: 前进/后退
j/l: 左转/右转
u/o/m/.: 组合运动

q/z: 增加/减少速度
w/x: 增加/减少转速
空格: 紧急停止
```

---

## 📊 OctoMap + Costmap 可视化说明

### 动态概率在OctoMap中的表现

当机器人在Gazebo中移动时，你会在RViz中看到：

1. **静态物体（高置信度）**：
   - 墙壁、家具等被标记为**绿色占据体素**
   - 对应 `/ydm/static_cloud_cam` 点云
   - Alpha通道值高（接近255），表示静态概率 w_static 接近1.0

2. **动态物体（低置信度）**：
   - 行人、移动物体被标记为**红色点云**
   - 对应 `/ydm/dynamic_cloud_cam` 点云
   - Alpha通道值低（接近0），表示动态概率 p_dyn 接近1.0
   - **不会被添加到OctoMap**，避免形成永久障碍

3. **自由空间（清除障碍）**：
   - 相机射线扫过的空间标记为透明
   - 对应 `/ydm/free_space_cloud_cam` 点云
   - 用于清除之前误判的动态物体痕迹

### Costmap导航层效果

在`move_base`导航时，Costmap会：

- **静态层** (ydm_static)：
  - Marking + Clearing：将高置信度静态点添加为障碍
  - 用于规划绕开墙壁、家具等永久障碍物

- **动态层** (ydm_dynamic)：
  - Clearing only：仅用于清除，不添加障碍
  - 避免将行人标记为需要绕行的永久障碍

- **自由空间层** (ydm_free)：
  - 强制清除：即使其他传感器认为此处有障碍，相机看到是空的就清除
  - 恢复被动态物体遮挡的通行区域

### 参数调优观察

查看YDM动态概率参数的效果：

```bash
# 在RViz中观察：
# 1. 静态点云颜色：白色=高置信度，灰色=中等，黑色=低置信度
# 2. OctoMap占据体素：只应包含真正静态的结构
# 3. Costmap红色障碍区：动态物体移开后应快速消失
```

如果发现边缘泄露（动态物体边缘被错误标记为静态）：
- 增加 `YDM_REFINE_DILATE` (当前7)
- 减少 `YDM_OBS_STRIDE` (当前2)
- 增加 `YDM_OBS_WARMUP_FRAMES` (当前30)

---

## 📊 RViz 显示项快速添加

1. **ORB-SLAM3 轨迹**
   - Add → Path → Topic: `/ydm/camera_path`

RViz会自动启动并加载预配置，你应该已经看到：

1. **ORB-SLAM3 相机轨迹**
   - Topic: `/ydm/camera_path` (Path)
   - 显示相机在地图中的移动轨迹

2. **OctoMap 3D地图**
   - Topic: `/octomap_full` (OccupancyGrid)
   - 绿色体素 = 占据空间，透明 = 自由空间

3. **静态点云（带动态概率）**
   - Topic: `/ydm/static_cloud_cam` (PointCloud2)
   - Color Transformer: **RGBA** 
   - 白色 = 高置信度静态，灰色 = 中等，黑色 = 低置信度

4. **动态点云**
   - Topic: `/ydm/dynamic_cloud_cam` (PointCloud2)
   - 红色点云，表示检测到的动态物体

5. **Costmap图层**
   - `/move_base/global_costmap/costmap`: 全局规划
   - `/move_base/local_costmap/costmap`: 局部避障
   - 红色 = 障碍物，蓝色 = 膨胀区，透明 = 自由

6. **TF变换树**
   - `map → camera → camera_optical`
   - 显示所有坐标系关系

### 可选显示项

- **2D投影地图**: `/ydm/projected_map` (Map)
- **Costmap**: `/move_base/global_costmap/costmap` (Map)
- **规划路径**: `/move_base/NavfnROS/plan` (Path)

---

## ⚙️ 配置调整

### 话题名称

如果你的Gazebo相机话题不同，修改 [`run_gazebo_turtlebot.sh`](run_gazebo_turtlebot.sh ):

```bash
RGB_TOPIC="/your_camera/rgb/image_raw"
DEPTH_TOPIC="/your_camera/depth/image_raw"
```

或在launch文件中：

```xml
<arg name="rgb_topic" default="/your_camera/rgb/image_raw"/>
<arg name="depth_topic" default="/your_camera/depth/image_raw"/>
```

### 相机标定参数

Gazebo相机的内参可能与TUM数据集不同，需要创建新的YAML：

```bash
cp Examples/RGB-D/TUM1.yaml Examples/RGB-D/Gazebo_TurtleBot.yaml
# 编辑 Gazebo_TurtleBot.yaml，修改相机参数
```

然后在脚本中使用：
```bash
SETTINGS_PATH="Examples/RGB-D/Gazebo_TurtleBot.yaml" ./run_gazebo_turtlebot.sh
```

### 动态概率阈值

如果检测效果不好，调整：

```bash
# 更激进的动态剔除
export YDM_DYNPROB_TAU_DROP=0.6

# 更大的膨胀核（覆盖边缘）
export YDM_REFINE_DILATE=9

# 每帧观测（消除滞后，但计算量大）
export YDM_OBS_STRIDE=1
```

### OctoMap分辨率

编辑 `ros_ws/octomap_server.launch`：

```xml
<!-- 更精细的地图 -->
<param name="resolution" value="0.05"/>  <!-- 5cm -->

<!-- 更粗糙但更快 -->
<param name="resolution" value="0.15"/>  <!-- 15cm -->
```

---

## 🐛 故障排查

### 问题1: 未检测到相机话题

```bash
⚠️  警告: 未检测到 /rgbd_camera/rgb/image_raw 话题
```

**解决**：
1. 检查Gazebo是否启动：`rosnode list | grep gazebo`
2. 检查话题名称：`rostopic list | grep camera`
3. 修改脚本中的话题名称

### 问题2: ORB-SLAM初始化失败

**原因**：
- 相机静止不动
- 场景纹理不足
- 相机参数不匹配

**解决**：
1. 使用键盘控制移动TurtleBot
2. 确保场景有足够纹理（不要对着白墙）
3. 检查相机标定参数

### 问题3: OctoMap中有大量动态残影

**解决**：
```bash
# 增大动态阈值
export YDM_DYNPROB_TAU_DROP=0.6

# 减少观测滞后
export YDM_OBS_STRIDE=1

# 启用动态概率过滤
rosrun ydm_slam_ros dynprob_filter.py
```

### 问题4: 键盘控制节点启动失败

**原因**：缺少teleop包

**解决**：
```bash
# 安装TurtleBot3 teleop
sudo apt install ros-noetic-turtlebot3-teleop

# 或通用teleop
sudo apt install ros-noetic-teleop-twist-keyboard
```

### 问题5: RViz中看不到点云

**检查**：
1. Fixed Frame设置为 `map`
2. 点云话题是否发布：`rostopic echo /ydm/static_cloud_map -n 1`
3. TF树是否完整：`rosrun tf view_frames`

---

## 📈 性能优化

### 降低计算负载

```bash
# 1. 降低观测频率
export YDM_OBS_STRIDE=3  # 每3帧观测一次

# 2. 降低点云密度
export YDM_PCD_PIXEL_STRIDE=4  # 从2增加到4

# 3. 禁用可视化
export YDM_VIEW_DEBUG=0
export YDM_DRAW_DYNPROB=0

# 4. 降低OctoMap更新频率
# 编辑 octomap_server.launch
# <param name="filter_speckles" value="false"/>
```

### 提高建图精度

```bash
# 1. 增加观测频率
export YDM_OBS_STRIDE=1

# 2. 增加FlowNet迭代
export YDM_RESIDUAL_ITERATIONS=7

# 3. 更精细的OctoMap
# resolution: 0.05
```

---

## 📝 环境变量完整列表

| 变量 | 默认值 | 说明 |
|------|--------|------|
| `RGB_TOPIC` | `/rgbd_camera/rgb/image_raw` | RGB图像话题 |
| `DEPTH_TOPIC` | `/rgbd_camera/depth/image_raw` | 深度图像话题 |
| `ENABLE_OCTOMAP` | `1` | 启用OctoMap |
| `ENABLE_KEYBOARD` | `1` | 启用键盘控制 |
| `YDM_OBS_STRIDE` | `2` | 观测步长 |
| `YDM_OBS_WARMUP_FRAMES` | `30` | 预热帧数 |
| `YDM_DYNPROB_TAU_DROP` | `0.55` | 动态阈值 |
| `YDM_REFINE_DILATE` | `7` | 膨胀核大小 |

---

## 🎯 推荐工作流

1. **启动Gazebo环境**
   ```bash
   roslaunch turtlebot3_gazebo turtlebot3_world.launch
   ```

2. **启动YDM-SLAM系统**
   ```bash
   ./run_gazebo_turtlebot.sh
   ```

3. **初始化SLAM**
   - 使用键盘控制移动机器人
   - 等待ORB-SLAM初始化完成（看到绿色轨迹）

4. **查看建图效果**
   - 在RViz中观察OctoMap
   - 检查动态物体是否正确剔除

5. **（可选）启用导航**
   ```bash
   ENABLE_COSTMAP=1 ./run_gazebo_turtlebot.sh
   # 在RViz中发送导航目标
   ```

---

## 📚 相关文档

- **OctoMap集成指南**: [`ros_ws/OCTOMAP_COSTMAP_INTEGRATION.md`](ros_ws/OCTOMAP_COSTMAP_INTEGRATION.md )
- **实现总结**: [`OCTOMAP_INTEGRATION_SUMMARY.md`](OCTOMAP_INTEGRATION_SUMMARY.md )
- **快速开始**: [`ros_ws/README.md`](ros_ws/README.md )

---

**祝你实验顺利！🎉**
