#!/usr/bin/env bash
set -euo pipefail

echo "========================================="
echo "导航系统调试脚本"
echo "检查 Theta* 全局规划器 和 TEB 局部规划器"
echo "========================================="

# 检查ROS环境
source /opt/ros/noetic/setup.bash
if [[ -f "./ros_ws/devel/setup.bash" ]]; then
    source "./ros_ws/devel/setup.bash"
fi

echo "1. 检查move_base状态..."
timeout 3 rostopic echo /move_base/status -n 1 2>/dev/null || echo "   ❌ 无法获取move_base状态"
sleep 1

echo ""
echo "2. 检查当前目标..."
timeout 3 rostopic echo /move_base/current_goal -n 1 2>/dev/null || echo "   ❌ 无当前目标"
sleep 1

echo ""
echo "3. 检查Theta*全局规划器输出..."
timeout 3 rostopic echo /ydm/global_plan -n 1 2>/dev/null || echo "   ❌ YDM全局规划器无输出"
sleep 2

echo ""
echo "4. 检查move_base全局路径..."
timeout 3 rostopic echo /move_base/global_path -n 1 2>/dev/null || echo "   ❌ move_base全局路径为空"
sleep 1

echo ""
echo "5. 检查TEB局部规划器输出..."
timeout 3 rostopic echo /move_base/TebLocalPlannerROS/global_plan -n 1 2>/dev/null || echo "   ❌ TEB规划器未接收全局路径"
sleep 2

echo ""
echo "6. 检查局部路径..."
timeout 3 rostopic echo /move_base/TebLocalPlannerROS/local_plan -n 1 2>/dev/null || echo "   ❌ TEB局部路径为空"
sleep 1

echo ""
echo "7. 检查cmd_vel输出..."
timeout 3 rostopic echo /cmd_vel -n 3 2>/dev/null || echo "   ❌ 无速度指令"
sleep 2

echo ""
echo "8. 检查恢复行为状态..."
timeout 3 rostopic echo /move_base/recovery_status -n 1 2>/dev/null || echo "   ❌ 无恢复状态信息"
sleep 1

echo ""
echo "9. 检查costmap信息..."
echo "   全局costmap更新:"
timeout 2 rostopic echo /move_base/global_costmap/costmap_updates -n 1 2>/dev/null | head -3 || echo "   ❌ 全局costmap无更新"
sleep 2

echo "   局部costmap更新:"
timeout 2 rostopic echo /move_base/local_costmap/costmap_updates -n 1 2>/dev/null | head -3 || echo "   ❌ 局部costmap无更新"
sleep 2

echo ""
echo "10. 检查TF树连接..."
echo "   map -> odom:"
timeout 2 rosrun tf tf_echo map odom 2>/dev/null | head -5 || echo "   ❌ map->odom TF断开"
sleep 1

echo "   odom -> base_link:"
timeout 2 rosrun tf tf_echo odom base_link 2>/dev/null | head -5 || echo "   ❌ odom->base_link TF断开"
sleep 2

echo ""
echo "11. 检查参数配置..."
echo "   全局规划器: $(rosparam get /move_base/base_global_planner 2>/dev/null || echo "未设置")"
echo "   局部规划器: $(rosparam get /move_base/base_local_planner 2>/dev/null || echo "未设置")"
sleep 1

echo "   TEB参数:"
echo "     max_vel_x: $(rosparam get /move_base/TebLocalPlannerROS/max_vel_x 2>/dev/null || echo "未设置")"
echo "     xy_goal_tolerance: $(rosparam get /move_base/TebLocalPlannerROS/xy_goal_tolerance 2>/dev/null || echo "未设置")"
echo "     yaw_goal_tolerance: $(rosparam get /move_base/TebLocalPlannerROS/yaw_goal_tolerance 2>/dev/null || echo "未设置")"
sleep 2

echo ""
echo "========================================="
echo "调试完成！"
echo "如果发现问题，检查以下几点："
echo "1. YDM Theta*规划器是否生成有效路径"
echo "2. move_base是否正确接收全局路径"
echo "3. TEB规划器是否收到全局路径并生成局部路径"
echo "4. costmap是否正常更新"
echo "5. TF树是否完整连接"
echo "========================================="