#!/bin/bash
# 机器人卡住问题修复脚本

echo "=========================================="
echo " 机器人卡住诊断与修复"
echo "=========================================="
echo ""

echo "[1/5] 检查当前状态..."
echo "  MBF状态:"
timeout 2 rostopic echo /move_base_flex/move_base/status -n 1 2>&1 | grep -A 3 "status:"
echo ""

echo "[2/5] 清除 costmap..."
timeout 3 rosservice call /move_base_flex/clear_costmaps "{}" 2>&1
echo "✅ Costmap 已清除"
echo ""

echo "[3/5] 检查当前目标..."
timeout 2 rostopic echo /move_base_simple/goal -n 1 2>&1 | grep -A 10 "pose:" | head -8
echo ""

echo "[4/5] 尝试重新发布目标（触发重新规划）..."
# 取消当前目标
timeout 2 rostopic pub /move_base_flex/move_base/cancel actionlib_msgs/GoalID "{}" --once 2>&1
sleep 1
echo "✅ 已取消当前目标"
echo ""

echo "[5/5] 建议操作:"
echo "  选项1: 等待探索器自动选择新目标（lock_duration=15秒后）"
echo "  选项2: 调整参数放宽规划约束:"
echo "    rosparam set /ydm_frontier_explorer/unknown_ratio_max 0.5"
echo "    rosparam set /ydm_frontier_explorer/max_yaw_change 1.57"
echo "  选项3: 切换到Navfn规划器:"
echo "    rosparam set /move_base_flex/planner 'Navfn'"
echo "  选项4: 手动指定简单目标测试:"
echo "    rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped '{header: {frame_id: \"map\"}, pose: {position: {x: -3.0, y: -3.0}, orientation: {w: 1.0}}}'"
echo ""
echo "=========================================="
echo " 监控命令"
echo "=========================================="
echo "# 查看MBF状态"
echo "watch -n 1 'rostopic echo /move_base_flex/move_base/status -n 1 2>&1 | grep -A 3 status:'"
echo ""
echo "# 查看速度输出"
echo "rostopic echo /cmd_vel"
echo ""
echo "# 查看探索器选择"
echo "rostopic echo /ydm/selected_cluster_id"
echo ""
