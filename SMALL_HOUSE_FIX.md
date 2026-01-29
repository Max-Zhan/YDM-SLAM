# AWS Small House World - 快速修复说明

## 问题已修复 ✅

### 修复内容

1. **Launch文件修复**: 使用已有的 `turtlebot3_burger_rgbd.urdf.xacro` 而不是尝试单独加载RealSense插件
2. **相机话题更新**:
   - RGB: `/camera/color/image_raw`
   - Depth: `/camera/depth/image_raw`
3. **相机frame更新**: `realsense_color_optical_frame`
4. **ROS日志清理**: 已清理超过1GB的日志

### 相机话题对比

| 配置 | RGB Topic | Depth Topic | Frame |
|------|-----------|-------------|-------|
| **Gazebo TurtleBot3 World** | `/realsense_gazebo_plugin/camera/color/image_raw` | `/realsense_gazebo_plugin/camera/depth/image_raw` | `rgbd_camera_color_optical_frame` |
| **Small House World** | `/camera/color/image_raw` | `/camera/depth/image_raw` | `realsense_color_optical_frame` |

## 现在可以运行了！

```bash
# 完整实验（推荐）
./run_small_house_experiment.sh

# 或者仅启动Gazebo
./launch_small_house.sh
```

## 相机配置详情

从 `turtlebot3_burger_rgbd.urdf.xacro` 中的配置：

- **相机位置**:
  - X: 0m (base_link中心)
  - Y: 0m
  - Z: 0.30m (高度30cm)

- **相机参数**:
  - 分辨率: 640x480
  - FOV: 1.047 rad (60度)
  - 更新率: 30 Hz
  - 深度范围: 0.1m - 5.0m

- **发布的话题**:
  - `/camera/color/image_raw` - RGB图像
  - `/camera/depth/image_raw` - 深度图像
  - `/camera/color/camera_info` - RGB相机信息
  - `/camera/depth/camera_info` - 深度相机信息
  - `/camera/depth/points` - 点云
  - `/camera/infra1/image_raw` - 红外1
  - `/camera/infra2/image_raw` - 红外2

## 验证相机工作

```bash
# 检查话题
rostopic list | grep camera

# 查看RGB图像
rostopic hz /camera/color/image_raw

# 查看深度图像
rostopic hz /camera/depth/image_raw

# 可视化RGB
rosrun image_view image_view image:=/camera/color/image_raw

# 可视化深度
rosrun image_view image_view image:=/camera/depth/image_raw
```

## 如果需要切换回TurtleBot3 World

```bash
# TurtleBot3 World使用不同的话题
export RGB_TOPIC=/realsense_gazebo_plugin/camera/color/image_raw
export DEPTH_TOPIC=/realsense_gazebo_plugin/camera/depth/image_raw

./run_gazebo_turtlebot.sh
```

## 故障排除

### 问题: 机器人没有出现

```bash
# 检查URDF是否正确加载
rosparam get /robot_description | head -20

# 检查Gazebo模型
rosservice call /gazebo/get_model_state '{model_name: turtlebot3_burger_rgbd}'
```

### 问题: 相机没有数据

```bash
# 检查RealSense插件是否加载
rostopic list | grep camera

# 检查Gazebo日志
tail -f ~/.gazebo/server-*.log
```

### 问题: TF错误

```bash
# 查看TF树
rosrun tf view_frames
evince frames.pdf

# 检查特定TF
rosrun tf tf_echo base_footprint realsense_color_optical_frame
```

## 下一步

现在您可以：
1. 运行 `./run_small_house_experiment.sh` 开始实验
2. 在Small House中测试YDM-SLAM
3. 探索不同的房间和场景
4. 对比与TurtleBot3 World的性能差异

详细使用说明请参考 [SMALL_HOUSE_GUIDE.md](SMALL_HOUSE_GUIDE.md)
