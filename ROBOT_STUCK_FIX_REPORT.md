# 机器人卡住问题解决报告

## 问题现象
- **症状**: ydm_frontier_explorer 节点存在，但机器人不动
- **时间**: 2026-02-01 20:17 启动后

## 诊断过程

### 1. 节点状态检查 ✅
- ydm_frontier_explorer 正常运行 (PID: 62913)
- 所有必需话题都在发布
- 参数正确加载 (max_yaw_change=1.047, lambda_heading=60.0)

### 2. 数据流检查
- ✅ Costmap 正常发布 (/ydm/global_costmap_inflated)
- ✅ Frontiers 被检测到
- ✅ Cluster 被选中 (ID: 15)
- ✅ 探索器生成了路径 (/ydm/global_plan)
- ✅ 目标被发送到 /move_base_simple/goal
- ❌ **MBF 规划失败** (status: 4, "Planner failed")
- ❌ **没有 cmd_vel 输出**

### 3. 根本原因
**YdmThetaStar 全局规划器无法为目标生成可行路径**

可能原因：
1. 目标位置在膨胀的障碍物区域内
2. 起点到目标之间没有满足约束的路径
3. 约束过于严格：
   - `unknown_ratio_max: 0.20` (路径中最多20%未知空间) - **太严格**
   - `max_yaw_change: 1.047` (60度) - **可能过于保守**

### 4. 失败传播链
```
探索器选择目标 → 发送到MBF → YdmThetaStar规划失败 → 
MBF返回status:4 → 探索器锁定目标(15秒) → 机器人卡住
```

## 解决方案

### 临时修复（已执行）✅
1. **清除 costmap**:
   ```bash
   rosservice call /move_base_flex/clear_costmaps "{}"
   ```

2. **放宽探索参数**:
   ```bash
   rosparam set /ydm_frontier_explorer/unknown_ratio_max 0.5
   rosparam set /ydm_frontier_explorer/max_yaw_change 1.57
   ```

3. **切换到 Navfn 规划器**:
   ```bash
   rosparam set /move_base_flex/planner 'Navfn'
   ```

4. **取消失败的目标**:
   ```bash
   rostopic pub /move_base_flex/move_base/cancel actionlib_msgs/GoalID "{}" --once
   ```

### 永久修复（配置文件）✅
已更新 `exploration.yaml`:
- `unknown_ratio_max: 0.20 → 0.50` (探索任务需要宽松的未知空间约束)
- `max_unk_run: 2.0 → 3.0` (连续未知区域)
- `max_yaw_change: 1.047 → 1.57` (60° → 90°，避免过度约束)

## 验证结果 ✅

测试命令：
```bash
timeout 10 rostopic echo /cmd_vel -n 2
```

输出：
```
angular:
  z: -0.802903614193201  # 机器人正在旋转对齐目标
```

**机器人恢复运动！**

## 经验教训

### 1. 参数平衡问题
之前为了保护 SLAM 避免大幅旋转，设置了严格的角度和未知空间约束。但这些约束在某些场景下会导致：
- 所有目标都无法规划路径
- 机器人完全卡住

**解决方案**: 
- 使用**分层约束** (评分惩罚 vs 硬约束)
- 探索任务必须允许更多未知空间 (0.5 而不是 0.2)
- 角度约束应该是软惩罚，而不是硬限制

### 2. 规划器鲁棒性
YdmThetaStar 对约束很敏感，在严格约束下容易失败。

**建议**:
- 保留 Navfn 作为备用规划器
- 或在 YdmThetaStar 中添加自动放松约束的机制

### 3. 失败恢复机制
当前探索器在目标失败后会锁定 15 秒，这可能导致长时间卡住。

**改进建议**:
- 检测连续失败后自动切换规划器
- 或自动放宽约束
- 或立即跳过失败的目标

## 最佳实践参数（探索任务）

```yaml
# 平衡 SLAM 保护和探索效率
lambda_heading: 60.0              # 中等角度惩罚
max_yaw_change: 1.57              # 90度 (软约束)
unknown_ratio_max: 0.50           # 探索任务需要宽松设置
max_unk_run: 3.0                  # 允许穿越一定未知区域
lethal_th: 50                     # 保守的障碍物阈值
```

## 监控命令

```bash
# 实时诊断
./fix_robot_stuck.sh

# 查看 MBF 状态
watch -n 1 'rostopic echo /move_base_flex/move_base/status -n 1 | grep -A 3 status:'

# 查看速度输出
rostopic echo /cmd_vel

# 查看探索器选择
rostopic echo /ydm/selected_cluster_id
```

## 快速修复脚本
已创建 `fix_robot_stuck.sh`，包含：
1. 清除 costmap
2. 取消当前目标
3. 参数调整建议
4. 监控命令

---
**状态**: ✅ 已解决
**机器人**: 正常运动中
**配置**: 已优化并保存
