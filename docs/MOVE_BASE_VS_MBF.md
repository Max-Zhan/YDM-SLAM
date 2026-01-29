# move_base vs move_base_flex 对比

## 快速对比表

| 特性 | move_base | move_base_flex |
|------|-----------|----------------|
| **架构** | 单一规划器/控制器 | 多规划器/控制器 |
| **错误处理** | 基础 | 详细错误代码 |
| **恢复行为** | 固定序列 | 灵活配置 |
| **运行时切换** | ❌ 不支持 | ✅ 支持 |
| **调试信息** | 有限 | 详细 |
| **向后兼容** | N/A | ✅ 兼容 move_base |
| **性能开销** | 低 | 略高 |
| **学习曲线** | 简单 | 中等 |

## 详细对比

### 1. 架构设计

**move_base**:
```
move_base
├─ global_planner (单一)
├─ local_planner (单一)
└─ recovery_behaviors (固定序列)
```

**move_base_flex**:
```
move_base_flex
├─ planners (列表)
│   ├─ YdmThetaStar
│   ├─ Navfn
│   └─ GlobalPlanner
├─ controllers (列表)
│   ├─ TrajectoryPlanner
│   └─ TEB
└─ recovery_behaviors (灵活配置)
```

### 2. Action 接口

**move_base**:
- 单一 action: `/move_base`
- 简单的目标/结果

**move_base_flex**:
- 多个 actions:
  - `/move_base_flex/move_base` (兼容接口)
  - `/move_base_flex/get_path` (仅规划)
  - `/move_base_flex/exe_path` (仅执行)
  - `/move_base_flex/recovery` (仅恢复)
- 详细的状态反馈

### 3. 错误处理

**move_base**:
```
ABORTED: "Failed to find a valid plan"
```
- 简单的错误消息
- 难以定位问题

**move_base_flex**:
```
Error Code: 50 (NO_VALID_PATH)
Message: "Global planner failed: goal in obstacle"
Planner: YdmThetaStar
```
- 详细的错误代码
- 明确的失败原因
- 指明失败的组件

### 4. 参数配置

**move_base**:
```yaml
# 单一规划器
base_global_planner: "navfn/NavfnROS"
base_local_planner: "base_local_planner/TrajectoryPlannerROS"

# 固定参数命名空间
NavfnROS:
  allow_unknown: true
```

**move_base_flex**:
```yaml
# 多规划器列表
planners:
  - name: Navfn
    type: navfn/NavfnROS
  - name: YdmThetaStar
    type: ydm_exploration_planner/YdmThetaStarPlanner

# 默认选择
default_planner: YdmThetaStar

# 每个规划器独立配置
Navfn:
  allow_unknown: true
YdmThetaStar:
  unknown_ratio_max: 0.65
```

### 5. 运行时控制

**move_base**:
- ❌ 无法运行时切换规划器
- ❌ 无法运行时切换控制器
- ✅ 可以动态调整参数

**move_base_flex**:
- ✅ 运行时切换规划器:
  ```bash
  rosservice call /move_base_flex/set_planner "planner: 'Navfn'"
  ```
- ✅ 运行时切换控制器:
  ```bash
  rosservice call /move_base_flex/set_controller "controller: 'TEB'"
  ```
- ✅ 动态调整参数

### 6. 恢复行为

**move_base**:
```yaml
# 固定序列
recovery_behaviors:
  - {name: conservative_reset, type: clear_costmap_recovery/ClearCostmapRecovery}
  - {name: rotate_recovery, type: rotate_recovery/RotateRecovery}
  - {name: aggressive_reset, type: clear_costmap_recovery/ClearCostmapRecovery}
```
- 按顺序执行
- 失败后重试整个序列

**move_base_flex**:
```yaml
# 灵活配置
recovery_behaviors:
  - name: conservative_reset
    type: clear_costmap_recovery/ClearCostmapRecovery
  - name: rotate_recovery
    type: rotate_recovery/RotateRecovery
  - name: aggressive_reset
    type: clear_costmap_recovery/ClearCostmapRecovery

# 可以单独调用
recovery_enabled: true
max_recovery_behaviors_tries: 3
```
- 可以单独调用恢复行为
- 更智能的重试策略
- 可以跳过某些恢复行为

### 7. 调试和监控

**move_base**:
```bash
# 基础状态
rostopic echo /move_base/status

# 有限的诊断信息
rosnode info /move_base
```

**move_base_flex**:
```bash
# 详细状态
rostopic echo /move_base_flex/status

# 当前规划器/控制器
rosparam get /move_base_flex/current_planner
rosparam get /move_base_flex/current_controller

# 各组件独立的话题
rostopic echo /move_base_flex/YdmThetaStar/plan
rostopic echo /move_base_flex/TrajectoryPlanner/local_plan

# 详细的错误信息
rostopic echo /move_base_flex/result
```

### 8. 性能

**move_base**:
- CPU: 低
- 内存: 低
- 延迟: 低

**move_base_flex**:
- CPU: 略高 (~5-10%)
- 内存: 略高 (~10-20MB)
- 延迟: 略高 (~10-20ms)

对于大多数应用，性能差异可以忽略。

### 9. 使用场景

**适合 move_base**:
- ✅ 简单的导航任务
- ✅ 单一规划器/控制器足够
- ✅ 不需要运行时切换
- ✅ 资源受限的系统
- ✅ 快速原型开发

**适合 move_base_flex**:
- ✅ 复杂的导航任务
- ✅ 需要多种规划策略
- ✅ 需要运行时切换
- ✅ 需要详细的错误诊断
- ✅ 生产环境部署
- ✅ 研究和实验

### 10. 迁移成本

**从 move_base 到 move_base_flex**:
- 配置文件: 需要重新组织
- Launch 文件: 需要修改
- 代码: 无需修改（使用兼容接口）
- 测试: 需要重新测试
- 时间: 1-2 天

**从 move_base_flex 回到 move_base**:
- 简单，只需切换 launch 文件

## 实际案例对比

### 案例 1: 规划失败

**move_base**:
```
[ERROR] [1234567890.123]: Failed to find a valid plan
```
- 不知道为什么失败
- 不知道哪个组件失败
- 难以调试

**move_base_flex**:
```
[ERROR] [1234567890.123]: Planning failed
  Error Code: 50 (NO_VALID_PATH)
  Planner: YdmThetaStar
  Message: Goal is in obstacle (cost: 254)
  Costmap: global_costmap
```
- 明确的失败原因
- 知道哪个组件失败
- 容易调试和修复

### 案例 2: 动态环境

**move_base**:
- 使用单一规划器
- 如果规划器不适合当前环境，只能重启节点

**move_base_flex**:
```bash
# 开阔区域：使用快速规划器
rosservice call /move_base_flex/set_planner "planner: 'Navfn'"

# 复杂环境：使用高级规划器
rosservice call /move_base_flex/set_planner "planner: 'YdmThetaStar'"
```
- 运行时切换规划器
- 无需重启
- 适应不同环境

### 案例 3: 恢复行为

**move_base**:
```
1. Clear costmap (3m radius)
2. Rotate 360°
3. Clear costmap (全部)
4. 如果还失败 → ABORTED
```
- 固定序列
- 可能浪费时间在无效的恢复行为上

**move_base_flex**:
```
1. Clear costmap (3m radius)
   → 如果成功，继续导航
2. Rotate 360°
   → 如果成功，继续导航
3. Clear costmap (全部)
   → 如果成功，继续导航
4. 如果还失败 → 返回详细错误
```
- 智能重试
- 每步成功后立即继续
- 节省时间

## 推荐

### 对于 YDM-SLAM 项目

**推荐使用 move_base_flex**，因为：

1. ✅ **动态环境**: 你的系统处理动态障碍物，需要灵活的规划策略
2. ✅ **自定义规划器**: 你有 YdmThetaStarPlanner，可能需要与其他规划器对比
3. ✅ **调试需求**: 复杂的 SLAM + 导航系统需要详细的错误信息
4. ✅ **未来扩展**: 可能需要添加更多规划器或控制器
5. ✅ **生产就绪**: 更好的错误处理适合实际部署

### 迁移建议

1. **阶段 1**: 安装并测试基本功能（1天）
2. **阶段 2**: 调整参数优化性能（1-2天）
3. **阶段 3**: 在实际场景中验证（1周）
4. **阶段 4**: 完全切换到 move_base_flex（之后）

### 保留 move_base 作为备份

在 `ydm_all_in_one.launch` 中保留两种选项：
```xml
<arg name="use_move_base_flex" default="false" />
```

这样可以：
- 快速回滚到 move_base
- 对比两种实现的性能
- 逐步迁移

## 总结

| 方面 | move_base | move_base_flex | 推荐 |
|------|-----------|----------------|------|
| **简单性** | ⭐⭐⭐⭐⭐ | ⭐⭐⭐ | 简单项目: move_base |
| **灵活性** | ⭐⭐ | ⭐⭐⭐⭐⭐ | 复杂项目: MBF |
| **调试性** | ⭐⭐ | ⭐⭐⭐⭐⭐ | 生产环境: MBF |
| **性能** | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | 资源受限: move_base |
| **扩展性** | ⭐⭐ | ⭐⭐⭐⭐⭐ | 研究项目: MBF |

**对于 YDM-SLAM**: 推荐使用 **move_base_flex** ⭐⭐⭐⭐⭐
