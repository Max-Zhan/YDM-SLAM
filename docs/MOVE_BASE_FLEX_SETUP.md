# move_base 迁移到 move_base_flex - 完整指南

## 📋 已完成的工作

我已经为你完成了从 move_base 到 move_base_flex 的完整迁移准备：

### 1. 创建的配置文件

✅ **Launch 文件**:
- `ros_ws/src/ydm_move_base_demo/launch/move_base_flex_ydm.launch`
  - 完整的 move_base_flex 启动配置
  - 兼容现有的 YDM 代价地图
  - 支持 YdmThetaStarPlanner 和其他规划器

✅ **配置文件**:
- `ros_ws/src/ydm_move_base_demo/config/mbf_costmap_nav_params.yaml`
  - MBF 核心参数
  - 频率、超时、容差等设置

- `ros_ws/src/ydm_move_base_demo/config/mbf_planners.yaml`
  - 规划器列表配置
  - 支持 YdmThetaStar, Navfn, GlobalPlanner

- `ros_ws/src/ydm_move_base_demo/config/mbf_recovery_behaviors.yaml`
  - 恢复行为配置
  - 智能重试策略

✅ **主启动文件更新**:
- `ros_ws/src/ydm_octomap_bridge/launch/ydm_all_in_one.launch`
  - 添加 `use_move_base_flex` 参数
  - 支持在 move_base 和 move_base_flex 之间切换

### 2. 创建的文档

✅ **MOVE_BASE_FLEX_MIGRATION.md**:
- 完整的迁移指南
- 安装步骤
- 配置说明
- 故障排除

✅ **MOVE_BASE_VS_MBF.md**:
- 详细的对比分析
- 使用场景推荐
- 实际案例对比

✅ **install_move_base_flex.sh**:
- 自动安装脚本
- 配置验证
- 编译测试

## 🚀 快速开始

### 步骤 1: 安装 move_base_flex

```bash
./install_move_base_flex.sh
```

这个脚本会：
1. 检查并安装 move_base_flex
2. 验证所有配置文件
3. 编译 ROS 工作空间
4. 测试配置正确性

### 步骤 2: 测试 move_base_flex

**方法 A: 使用环境变量**
```bash
# 在 run_gazebo_turtlebot.sh 中添加:
export USE_MOVE_BASE_FLEX=1

# 然后运行
./run_gazebo_turtlebot.sh
```

**方法 B: 使用 launch 参数**
```bash
# 启动 Gazebo 和 SLAM
./run_gazebo_turtlebot.sh

# 在另一个终端启动导航（使用 MBF）
roslaunch ydm_octomap_bridge ydm_all_in_one.launch use_move_base_flex:=true
```

### 步骤 3: 验证运行

```bash
# 检查节点
rosnode list | grep move_base_flex

# 检查 topics
rostopic list | grep move_base_flex

# 查看状态
rostopic echo /move_base_flex/status
```

### 步骤 4: 设置导航目标

在 RViz 中：
1. 点击 "2D Nav Goal"
2. 在地图上点击设置目标
3. 机器人应该开始导航

## 🔧 高级功能

### 运行时切换规划器

```bash
# 切换到 Navfn（快速规划）
rosservice call /move_base_flex/set_planner "planner: 'Navfn'"

# 切换到 YdmThetaStar（高级规划）
rosservice call /move_base_flex/set_planner "planner: 'YdmThetaStar'"

# 查看当前规划器
rosparam get /move_base_flex/current_planner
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

## 📊 监控和调试

### 查看详细状态

```bash
# 导航状态
rostopic echo /move_base_flex/status

# 全局路径
rostopic echo /move_base_flex/YdmThetaStar/plan

# 局部路径
rostopic echo /move_base_flex/TrajectoryPlanner/local_plan

# 错误信息
rostopic echo /move_base_flex/result
```

### 性能监控

```bash
# 规划频率
rostopic hz /move_base_flex/YdmThetaStar/plan

# 控制频率
rostopic hz /cmd_vel

# CPU 使用
top -p $(pgrep -f move_base_flex)
```

## 🔄 回滚到 move_base

如果需要回滚：

```bash
# 方法 1: 使用环境变量
export USE_MOVE_BASE_FLEX=0
./run_gazebo_turtlebot.sh

# 方法 2: 使用 launch 参数
roslaunch ydm_octomap_bridge ydm_all_in_one.launch use_move_base_flex:=false
```

## 📝 配置调整

### 调整规划频率

编辑 `mbf_costmap_nav_params.yaml`:
```yaml
# 更频繁的规划（更平滑但更耗CPU）
planner_frequency: 2.0

# 更频繁的控制（更快响应）
controller_frequency: 20.0
```

### 调整恢复行为

编辑 `mbf_recovery_behaviors.yaml`:
```yaml
# 更激进的清除
conservative_reset:
  reset_distance: 5.0  # 增加清除半径

# 更慢的旋转
rotate_recovery:
  max_rotational_vel: 0.05  # 降低旋转速度
```

### 添加新规划器

编辑 `mbf_planners.yaml`:
```yaml
planners:
  - name: YdmThetaStar
    type: ydm_exploration_planner/YdmThetaStarPlanner
  - name: Navfn
    type: navfn/NavfnROS
  - name: GlobalPlanner
    type: global_planner/GlobalPlanner
  - name: MyCustomPlanner  # 新增
    type: my_package/MyPlannerPlugin
```

## 🎯 推荐配置

### 对于动态环境（默认）

```yaml
# mbf_costmap_nav_params.yaml
planner_frequency: 1.0
controller_frequency: 10.0
recovery_enabled: true

# 使用 YdmThetaStar 规划器
default_planner: YdmThetaStar
```

### 对于静态环境

```yaml
# mbf_costmap_nav_params.yaml
planner_frequency: 0.5  # 降低规划频率
controller_frequency: 10.0
recovery_enabled: true

# 使用 Navfn 规划器（更快）
default_planner: Navfn
```

### 对于资源受限系统

```yaml
# mbf_costmap_nav_params.yaml
planner_frequency: 0.5
controller_frequency: 5.0  # 降低控制频率
recovery_enabled: false  # 禁用恢复行为

# 使用简单规划器
default_planner: Navfn
```

## 🐛 常见问题

### 问题 1: 找不到规划器插件

**错误**: `Could not load planner plugin: YdmThetaStar`

**解决**:
```bash
# 检查插件是否注册
rospack plugins --attrib=plugin nav_core

# 确保 ydm_exploration_planner 已编译
cd ros_ws
catkin_make
source devel/setup.bash
```

### 问题 2: Action 服务器超时

**错误**: `Waiting for action server to start`

**解决**:
```bash
# 检查节点是否运行
rosnode list | grep move_base_flex

# 检查日志
rosnode info /move_base_flex

# 重启节点
rosnode kill /move_base_flex
# 然后重新启动 launch 文件
```

### 问题 3: 规划失败

**错误**: `Planning failed with error code 50`

**解决**:
```bash
# 查看详细错误
rostopic echo /move_base_flex/result

# 检查代价地图
rostopic echo -n 1 /ydm/global_costmap_inflated

# 检查 TF 树
rosrun tf tf_echo map base_footprint

# 尝试切换规划器
rosservice call /move_base_flex/set_planner "planner: 'Navfn'"
```

## 📚 相关文档

- **MOVE_BASE_FLEX_MIGRATION.md** - 详细迁移指南
- **MOVE_BASE_VS_MBF.md** - 对比分析
- **PLANNING_FAILURE_ANALYSIS.md** - 规划失败诊断
- **HOW_TO_CHECK_SLAM_INIT.md** - SLAM 初始化检查

## 🎉 下一步

1. ✅ 运行 `./install_move_base_flex.sh` 安装
2. ✅ 测试基本导航功能
3. ⏳ 调整参数优化性能
4. ⏳ 在实际场景中验证
5. ⏳ 对比 move_base 和 move_base_flex 的性能
6. ⏳ 完全切换到 move_base_flex

## 💡 提示

- 保留 move_base 配置作为备份
- 逐步迁移，先在测试环境验证
- 使用详细的错误信息进行调试
- 利用运行时切换功能优化性能
- 记录不同配置的性能数据

祝你迁移顺利！🚀
