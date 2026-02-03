#!/usr/bin/env bash
# 诊断机器人后退和不按 plan 走的问题

set -euo pipefail

echo "=========================================="
echo " 机器人后退问题诊断"
echo "=========================================="
echo ""

source /opt/ros/noetic/setup.bash
if [[ -f "./ros_ws/devel/setup.bash" ]]; then
    source "./ros_ws/devel/setup.bash"
fi

echo "[1] 检查当前速度指令..."
cmd_vel=$(timeout 2 rostopic echo /cmd_vel -n 1 2>/dev/null || echo "")
if [ -n "$cmd_vel" ]; then
    linear_x=$(echo "$cmd_vel" | grep -A3 "linear:" | grep "x:" | awk '{print $2}')
    angular_z=$(echo "$cmd_vel" | grep -A3 "angular:" | grep "z:" | awk '{print $2}')
    echo "  当前速度指令:"
    echo "    linear.x: $linear_x"
    echo "    angular.z: $angular_z"
    
    # 检查是否在后退
    if [ "$(echo "$linear_x < 0" | bc -l 2>/dev/null || echo 0)" = "1" ]; then
        echo "  ⚠️  机器人正在后退！ (linear.x < 0)"
    fi
else
    echo "  ❌ 无速度指令"
fi
echo ""

echo "[2] 检查 TEB 参数配置..."
echo "  max_vel_x_backwards:"
backwards=$(rosparam get /move_base_flex/TebLocalPlannerROS/max_vel_x_backwards 2>/dev/null || echo "未设置")
echo "    $backwards"
if [ "$backwards" != "0.0" ] && [ "$backwards" != "0" ] && [ "$backwards" != "未设置" ]; then
    echo "  ⚠️  后退速度非零！建议设置为 0"
fi

echo "  allow_init_with_backwards_motion:"
allow_back=$(rosparam get /move_base_flex/TebLocalPlannerROS/allow_init_with_backwards_motion 2>/dev/null || echo "未设置")
echo "    $allow_back"
if [ "$allow_back" = "true" ] || [ "$allow_back" = "True" ]; then
    echo "  ⚠️  允许初始化时后退！建议设置为 false"
fi
echo ""

echo "[3] 检查全局路径..."
if timeout 2 rostopic echo /move_base_flex/ThetaStarPlanner/plan -n 1 2>/dev/null | grep -q "poses:"; then
    pose_count=$(timeout 2 rostopic echo /move_base_flex/ThetaStarPlanner/plan -n 1 2>/dev/null | grep -c "position:" || echo "0")
    echo "  ✅ 全局路径存在 (poses: $pose_count)"
    
    # 获取第一个路径点
    first_pose=$(timeout 2 rostopic echo /move_base_flex/ThetaStarPlanner/plan -n 1 2>/dev/null | grep -A2 "position:" | head -3)
    echo "  第一个路径点:"
    echo "$first_pose" | sed 's/^/    /'
else
    echo "  ❌ 全局路径不存在"
    echo "     问题: 没有全局规划，机器人可能在原地打转或后退"
fi
echo ""

echo "[4] 检查局部路径..."
if timeout 2 rostopic echo /move_base_flex/TebLocalPlannerROS/local_plan -n 1 2>/dev/null | grep -q "poses:"; then
    local_pose_count=$(timeout 2 rostopic echo /move_base_flex/TebLocalPlannerROS/local_plan -n 1 2>/dev/null | grep -c "position:" || echo "0")
    echo "  ✅ 局部路径存在 (poses: $local_pose_count)"
    
    # 检查局部路径方向
    first_local=$(timeout 2 rostopic echo /move_base_flex/TebLocalPlannerROS/local_plan -n 1 2>/dev/null | grep -A2 "poses:" | grep -A2 "position:" | head -3)
    echo "  第一个局部路径点:"
    echo "$first_local" | sed 's/^/    /'
else
    echo "  ❌ 局部路径不存在"
fi
echo ""

echo "[5] 检查机器人当前位姿..."
if timeout 2 rostopic echo /ydm/camera_pose -n 1 2>/dev/null | grep -q "position:"; then
    robot_pose=$(timeout 2 rostopic echo /ydm/camera_pose -n 1 2>/dev/null | grep -A3 "position:")
    echo "  当前位姿:"
    echo "$robot_pose" | sed 's/^/    /'
else
    echo "  ❌ 无法获取机器人位姿"
fi
echo ""

echo "[6] 检查 costmap 前方是否有障碍..."
echo "  检查 local_costmap 数据..."
if timeout 2 rostopic echo /move_base_flex/local_costmap/costmap -n 1 2>/dev/null | grep -q "data:"; then
    echo "  ✅ Local costmap 有数据"
    # 可以进一步分析 costmap 的障碍物分布
else
    echo "  ⚠️  Local costmap 无数据"
fi
echo ""

echo "[7] 检查导航目标..."
if timeout 2 rostopic echo /move_base_flex/current_goal -n 1 2>/dev/null | grep -q "pose:"; then
    goal_pose=$(timeout 2 rostopic echo /move_base_flex/current_goal -n 1 2>/dev/null | grep -A6 "pose:")
    echo "  当前目标:"
    echo "$goal_pose" | sed 's/^/    /'
else
    echo "  ❌ 没有当前目标"
fi
echo ""

echo "=========================================="
echo " 诊断总结"
echo "=========================================="
echo ""
echo "如果机器人后退："
echo "  1. 检查 TEB 配置:"
echo "     rosparam set /move_base_flex/TebLocalPlannerROS/max_vel_x_backwards 0.0"
echo "     rosparam set /move_base_flex/TebLocalPlannerROS/allow_init_with_backwards_motion false"
echo ""
echo "  2. 检查全局路径是否存在且合理"
echo "     rostopic echo /move_base_flex/ThetaStarPlanner/plan"
echo ""
echo "  3. 检查局部 costmap 是否前方有虚假障碍物"
echo "     在 RViz 中查看 /move_base_flex/local_costmap/costmap"
echo ""
echo "如果不按 plan 走："
echo "  1. 检查 global_plan_overwrite_orientation 是否为 true"
echo "  2. 检查 global_plan_viapoint_sep 值（建议 0.5-1.0）"
echo "  3. 增加 weight_kinematics_nh 让机器人更倾向于前向运动"
echo ""
echo "快速修复 (运行时):"
echo "  # 禁用后退"
echo "  rosparam set /move_base_flex/TebLocalPlannerROS/max_vel_x_backwards 0.0"
echo ""
echo "  # 增强前向运动倾向"
echo "  rosparam set /move_base_flex/TebLocalPlannerROS/weight_kinematics_nh 100.0"
echo ""
