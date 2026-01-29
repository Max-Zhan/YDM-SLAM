# move_base_flex 配置完成总结

## ✅ 已完成的修改

### 1. 修改的文件

**run_gazebo_turtlebot.sh**:
- ✅ 添加 `USE_MOVE_BASE_FLEX` 环境变量（默认值：1，启用 move_base_flex）
- ✅ 更新启动信息显示
- ✅ 在 roslaunch 命令中添加 `use_move_base_flex` 参数

### 2. 配置验证

运行 `./verify_mbf_config.sh` 的结果：
- ✅ move_base_flex 已安装
- ✅ 所有配置文件存在
- ✅ Launch 文件语法正确
- ✅ 启动脚本已更新

## 🚀 使用方法

### 方法 1: 使用 move_base_flex（默认）

```bash
./run_gazebo_turtlebot.sh
```

系统会自动使用 move_base_flex。

### 方法 2: 使用传统 move_base

```bash
USE_MOVE_BASE_FLEX=0 ./run_gazebo_turtlebot.sh
```

### 方法 3: 其他配置组合

```bash
# 使用 move_base_flex + TEB 控制器
USE_MOVE_BASE_FLEX=1 USE_TEB=1 ./run_gazebo_turtlebot.sh

# 使用 move_base_flex + Navfn 规划器
USE_MOVE_BASE_FLEX=1 USE_YDM_GLOBAL_PLANNER=0 ./run_gazebo_turtlebot.sh

# 使用传统 move_base + TEB
USE_MOVE_BASE_FLEX=0 USE_TEB=1 ./run_gazebo_turtlebot.sh
```

## 🔍 验证运行

### 1. 检查节点

```bash
# 如果使用 move_base_flex
rosnode list | grep move_base_flex

# 如果使用 move_base
rosnode list | grep move_base
```

### 2. 查看状态

```bash
# move_base_flex 状态
rostopic echo /move_base_flex/status

# move_base 状态
rostopic echo /move_base/status
```

### 3. 查看当前规划器

```bash
# move_base_flex
rosparam get /move_base_flex/current_planner

# move_base
rosparam get /move_base/base_global_planner
```

## 🎮 move_base_flex 高级功能

### 运行时切换规划器

```bash
# 切换到 Navfn（快速规划）
rosservice call /move_base_flex/set_planner "planner: 'Navfn'"

# 切换到 YdmThetaStar（高级规划）
rosservice call /move_base_flex/set_planner "planner: 'YdmThetaStar'"
```

### 运行时切换控制器

```bash
# 切换到 TEB（平滑轨迹）
rosservice call /move_base_flex/set_controller "controller: 'TEB'"

# 切换到 TrajectoryPlanner（快速响应）
rosservice call /move_base_flex/set_controller "controller: 'TrajectoryPlanner'"
```

### 手动触发恢复行为

```bash
# 清除代价地图
rosservice call /move_base_flex/clear_costmaps "{}"

# 执行旋转恢复
rosservice call /move_base_flex/recovery "behavior: 'rotate_recovery'"
```

## 📊 对比测试

### 测试 move_base_flex

```bash
# 终端 1: 启动系统
./run_gazebo_turtlebot.sh

# 终端 2: 启动 odom TF 发布器
./fix_odom_tf.sh

# 终端 3: 监控状态
rostopic echo /move_base_flex/status

# 在 RViz 中设置导航目标
```

### 测试 move_base

```bash
# 终端 1: 启动系统
USE_MOVE_BASE_FLEX=0 ./run_gazebo_turtlebot.sh

# 终端 2: 启动 odom TF 发布器
./fix_odom_tf.sh

# 终端 3: 监控状态
rostopic echo /move_base/status

# 在 RViz 中设置导航目标
```

## 🐛 故障排除

### 问题 1: 节点未启动

**症状**: `rosnode list` 没有显示 move_base_flex

**解决**:
```bash
# 检查日志
roslaunch ydm_octomap_bridge ydm_all_in_one.launch use_move_base_flex:=true

# 查看错误信息
```

### 问题 2: 规划器未找到

**症状**: `Could not load planner plugin`

**解决**:
```bash
# 重新编译
cd ros_ws
catkin_make
source devel/setup.bash

# 检查插件
rospack plugins --attrib=plugin nav_core
```

### 问题 3: Action 服务器超时

**症状**: `Waiting for action server`

**解决**:
```bash
# 检查节点
rosnode info /move_base_flex

# 检查 topics
rostopic list | grep move_base_flex

# 重启节点
rosnode kill /move_base_flex
# 然后重新启动 launch 文件
```

## 📝 配置文件位置

### move_base_flex 配置
- **核心参数**: `ros_ws/src/ydm_move_base_demo/config/mbf_costmap_nav_params.yaml`
- **规划器**: `ros_ws/src/ydm_move_base_demo/config/mbf_planners.yaml`
- **恢复行为**: `ros_ws/src/ydm_move_base_demo/config/mbf_recovery_behaviors.yaml`
- **启动文件**: `ros_ws/src/ydm_move_base_demo/launch/move_base_flex_ydm.launch`

### move_base 配置（保留）
- **启动文件**: `ros_ws/src/ydm_move_base_demo/launch/move_base_ydm_demo.launch`
- **配置文件**: `ros_ws/src/ydm_move_base_demo/config/*.yaml`

## 🎯 推荐配置

### 对于动态环境（默认）

```bash
# 使用 move_base_flex + YdmThetaStar
./run_gazebo_turtlebot.sh
```

配置特点：
- ✅ 支持动态障碍物
- ✅ 允许未知区域
- ✅ 智能恢复行为
- ✅ 运行时切换规划器

### 对于静态环境

```bash
# 使用 move_base_flex + Navfn
USE_YDM_GLOBAL_PLANNER=0 ./run_gazebo_turtlebot.sh
```

配置特点：
- ✅ 快速规划
- ✅ 低 CPU 使用
- ✅ 适合已知地图

### 对于平滑轨迹

```bash
# 使用 move_base_flex + TEB
USE_TEB=1 ./run_gazebo_turtlebot.sh
```

配置特点：
- ✅ 平滑的轨迹
- ✅ 更好的动态避障
- ✅ 适合差速驱动机器人

## 📚 相关文档

- **MOVE_BASE_FLEX_SETUP.md** - 完整设置指南
- **MOVE_BASE_FLEX_MIGRATION.md** - 迁移指南
- **MOVE_BASE_VS_MBF.md** - 对比分析
- **mbf_quick_ref.sh** - 快速参考

## 🎉 下一步

1. ✅ 配置已完成
2. ⏳ 测试基本导航
3. ⏳ 对比 move_base 和 move_base_flex 性能
4. ⏳ 调整参数优化
5. ⏳ 在实际场景中验证

## 💡 提示

- **默认使用 move_base_flex**: 系统现在默认使用 move_base_flex
- **随时切换**: 可以通过环境变量轻松切换回 move_base
- **保留备份**: 原有的 move_base 配置完全保留
- **逐步迁移**: 可以先测试，确认稳定后再完全切换

祝你使用愉快！🚀
