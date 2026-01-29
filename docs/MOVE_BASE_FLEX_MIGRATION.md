# move_base 迁移到 move_base_flex 指南

## 为什么使用 move_base_flex？

move_base_flex (MBF) 相比 move_base 的优势：

1. **更灵活的插件架构** - 支持多个规划器和控制器
2. **更好的错误处理** - 详细的错误代码和状态反馈
3. **改进的恢复行为** - 更智能的恢复策略
4. **更好的调试** - 详细的状态信息和可视化
5. **向后兼容** - 可以使用现有的 move_base 插件

## 安装步骤

### 1. 安装 move_base_flex

```bash
sudo apt-get update
sudo apt-get install ros-noetic-move-base-flex
```

### 2. 验证安装

```bash
rospack find mbf_costmap_nav
rospack find mbf_abstract_nav
```

## 迁移步骤

### 步骤 1: 创建 move_base_flex 配置文件

已创建以下文件：
- `move_base_flex_ydm.launch` - 主启动文件
- `mbf_costmap_nav_params.yaml` - MBF 核心参数
- `planners.yaml` - 规划器配置
- `controllers.yaml` - 控制器配置
- `recovery_behaviors.yaml` - 恢复行为配置

### 步骤 2: 更新主启动文件

在 `ydm_all_in_one.launch` 中添加参数：
```xml
<arg name="use_move_base_flex" default="false" />
```

### 步骤 3: 测试迁移

```bash
# 使用 move_base_flex
USE_MOVE_BASE_FLEX=1 ./run_gazebo_turtlebot.sh

# 或者在 launch 文件中设置
roslaunch ydm_octomap_bridge ydm_all_in_one.launch use_move_base_flex:=true
```

## 主要差异

### 1. 节点名称
- move_base: `/move_base`
- move_base_flex: `/move_base_flex`

### 2. Action 接口
- move_base: 单一 action `/move_base`
- move_base_flex: 多个 actions
  - `/move_base_flex/move_base` (兼容接口)
  - `/move_base_flex/get_path`
  - `/move_base_flex/exe_path`
  - `/move_base_flex/recovery`

### 3. 参数命名空间
- move_base: `/move_base/*`
- move_base_flex: `/move_base_flex/*`

### 4. 规划器/控制器配置
- move_base: `base_global_planner`, `base_local_planner`
- move_base_flex: `planners` 和 `controllers` 列表

## 配置说明

### mbf_costmap_nav_params.yaml

核心参数：
```yaml
# 机器人配置
robot_frame: base_footprint
global_frame: map
local_frame: odom

# 控制频率
controller_frequency: 10.0
controller_patience: 5.0

# 规划频率
planner_frequency: 1.0
planner_patience: 5.0

# 恢复行为
recovery_enabled: true
recovery_patience: 15.0
```

### planners.yaml

支持多个规划器：
```yaml
planners:
  - name: YdmThetaStar
    type: ydm_exploration_planner/YdmThetaStarPlanner
  - name: Navfn
    type: navfn/NavfnROS

# 默认规划器
default_planner: YdmThetaStar
```

### controllers.yaml

支持多个控制器：
```yaml
controllers:
  - name: TrajectoryPlanner
    type: base_local_planner/TrajectoryPlannerROS
  - name: TEB
    type: teb_local_planner/TebLocalPlannerROS

# 默认控制器
default_controller: TrajectoryPlanner
```

### recovery_behaviors.yaml

恢复行为序列：
```yaml
recovery_behaviors:
  - name: conservative_reset
    type: clear_costmap_recovery/ClearCostmapRecovery
  - name: rotate_recovery
    type: rotate_recovery/RotateRecovery
  - name: aggressive_reset
    type: clear_costmap_recovery/ClearCostmapRecovery
```

## 兼容性

### 向后兼容

move_base_flex 提供了 move_base 兼容接口：
- Action: `/move_base_flex/move_base` (兼容 move_base action)
- Topics: 相同的 topic 名称 (`/cmd_vel`, `/goal`, etc.)

### RViz 兼容

RViz 的 "2D Nav Goal" 工具可以直接使用：
- 自动连接到 `/move_base_flex/move_base` action
- 或者使用 topic `/move_base_simple/goal`

## 调试和监控

### 查看状态

```bash
# MBF 状态
rostopic echo /move_base_flex/status

# 当前规划器
rosparam get /move_base_flex/current_planner

# 当前控制器
rosparam get /move_base_flex/current_controller
```

### 切换规划器/控制器

```bash
# 切换规划器
rosservice call /move_base_flex/set_planner "planner: 'Navfn'"

# 切换控制器
rosservice call /move_base_flex/set_controller "controller: 'TEB'"
```

### 可视化

```bash
# 全局路径
rostopic echo /move_base_flex/GlobalPlanner/plan

# 局部路径
rostopic echo /move_base_flex/TrajectoryPlanner/local_plan
```

## 故障排除

### 问题 1: 规划器未找到

**错误**: `Could not load planner plugin`

**解决**:
```bash
# 检查插件是否安装
rospack plugins --attrib=plugin nav_core

# 检查规划器类型名称是否正确
rosparam get /move_base_flex/planners
```

### 问题 2: Action 连接失败

**错误**: `Waiting for action server`

**解决**:
```bash
# 检查 MBF 节点是否运行
rosnode list | grep move_base_flex

# 检查 action 服务器
rostopic list | grep move_base_flex
```

### 问题 3: 恢复行为失败

**错误**: `Recovery behavior failed`

**解决**:
```bash
# 检查恢复行为配置
rosparam get /move_base_flex/recovery_behaviors

# 禁用恢复行为测试
rosparam set /move_base_flex/recovery_enabled false
```

## 性能优化

### 1. 规划器选择

根据场景选择合适的规划器：
- **YdmThetaStar**: 动态环境，允许未知区域
- **Navfn**: 静态环境，快速规划
- **GlobalPlanner**: 平衡性能和质量

### 2. 控制器选择

根据机器人特性选择：
- **TrajectoryPlanner**: 差速驱动，简单快速
- **TEB**: 差速驱动，更平滑的轨迹
- **DWA**: 全向移动，动态避障

### 3. 频率调整

```yaml
# 高性能配置
controller_frequency: 20.0
planner_frequency: 2.0

# 低功耗配置
controller_frequency: 5.0
planner_frequency: 0.5
```

## 回滚到 move_base

如果需要回滚：

```bash
# 使用原始 move_base
USE_MOVE_BASE_FLEX=0 ./run_gazebo_turtlebot.sh

# 或者
roslaunch ydm_octomap_bridge ydm_all_in_one.launch use_move_base_flex:=false
```

## 下一步

1. ✅ 安装 move_base_flex
2. ✅ 创建配置文件（已完成）
3. ⏳ 测试基本导航
4. ⏳ 调整参数优化性能
5. ⏳ 测试恢复行为
6. ⏳ 在实际场景中验证

## 参考资源

- [move_base_flex Wiki](http://wiki.ros.org/move_base_flex)
- [move_base_flex GitHub](https://github.com/magazino/move_base_flex)
- [迁移指南](http://wiki.ros.org/move_base_flex/Tutorials/MigrationGuide)
