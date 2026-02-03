#!/usr/bin/env bash
# 机器人不动 + 目标消失 综合诊断脚本

set -euo pipefail

echo "=========================================="
echo " 机器人不动 + 目标消失 诊断"
echo "=========================================="
echo ""

# 检查ROS环境
source /opt/ros/noetic/setup.bash
if [[ -f "./ros_ws/devel/setup.bash" ]]; then
    source "./ros_ws/devel/setup.bash"
fi

echo "=========================================="
echo " 第一部分: 探索目标检查"
echo "=========================================="
echo ""

echo "[1] 检查 frontier 探索节点状态..."
if rosnode list 2>/dev/null | grep -q "ydm_frontier_explorer"; then
    echo "  ✅ ydm_frontier_explorer 运行中"
else
    echo "  ❌ ydm_frontier_explorer 未运行"
    echo "     目标消失的原因: 探索节点未启动"
    exit 1
fi
echo ""

echo "[2] 检查 frontier 发布状态..."
if timeout 2 rostopic hz /ydm/frontiers 2>&1 | grep -q "average rate"; then
    rate=$(timeout 2 rostopic hz /ydm/frontiers 2>&1 | grep "average rate" | awk '{print $3}')
    echo "  ✅ /ydm/frontiers 发布频率: ${rate} Hz"
else
    echo "  ⚠️  /ydm/frontiers 未发布或频率为0"
    echo "     目标消失的原因: 探索器未检测到frontier"
fi
echo ""

echo "[3] 检查 frontier 数量..."
frontier_data=$(timeout 2 rostopic echo /ydm/frontiers -n 1 2>/dev/null || echo "")
if [ -n "$frontier_data" ]; then
    frontier_count=$(echo "$frontier_data" | grep -c "x:" || echo "0")
    echo "  ℹ️  当前 frontier 点数量: $frontier_count"
    if [ "$frontier_count" -eq 0 ]; then
        echo "  ⚠️  没有 frontier 点"
        echo "     可能原因:"
        echo "       1. 环境已完全探索"
        echo "       2. costmap 未正确更新"
        echo "       3. frontier 检测参数太严格"
    fi
else
    echo "  ❌ 无法读取 /ydm/frontiers 数据"
fi
echo ""

echo "[4] 检查探索目标选择状态..."
if timeout 2 rostopic echo /ydm/frontier_explorer/selected_cluster_id -n 1 2>/dev/null | grep -q "data:"; then
    selected_id=$(timeout 2 rostopic echo /ydm/frontier_explorer/selected_cluster_id -n 1 2>/dev/null | grep "data:" | awk '{print $2}')
    echo "  ℹ️  当前选中的 cluster ID: $selected_id"
    if [ "$selected_id" = "-1" ]; then
        echo "  ⚠️  没有有效目标被选中 (ID=-1)"
        echo "     目标消失的主要原因！"
        echo "     可能原因:"
        echo "       1. 所有 frontier 都无法通过 stance 验证"
        echo "       2. 所有 frontier 都处于冷却期"
        echo "       3. 所有 frontier 角度超出限制"
        echo "       4. 规划器无法找到路径"
    fi
else
    echo "  ❌ 无法读取 selected_cluster_id"
fi
echo ""

echo "=========================================="
echo " 第二部分: 导航系统检查"
echo "=========================================="
echo ""

echo "[5] 检查 move_base_flex 节点..."
if rosnode list 2>/dev/null | grep -q "move_base_flex"; then
    echo "  ✅ move_base_flex 运行中"
else
    echo "  ❌ move_base_flex 未运行"
    echo "     机器人不动的原因: 导航节点未启动"
    exit 1
fi
echo ""

echo "[6] 检查当前导航目标..."
if timeout 2 rostopic echo /move_base_flex/current_goal -n 1 2>/dev/null | grep -q "pose:"; then
    echo "  ✅ 有当前导航目标"
    timeout 2 rostopic echo /move_base_flex/current_goal -n 1 2>/dev/null | grep -A2 "position:" | head -3
else
    echo "  ⚠️  没有当前导航目标"
    echo "     机器人不动的原因: 探索器未发送目标到 move_base_flex"
fi
echo ""

echo "[7] 检查 move_base_flex 状态..."
status=$(timeout 2 rostopic echo /move_base_flex/exe_path/result -n 1 2>/dev/null | grep "outcome:" | awk '{print $2}' || echo "无状态")
echo "  ℹ️  最近执行结果: $status"
if [ "$status" = "0" ]; then
    echo "  ✅ 上次执行成功"
elif [ "$status" != "无状态" ]; then
    echo "  ⚠️  上次执行失败 (outcome=$status)"
    echo "     机器人不动的原因: 导航执行失败"
fi
echo ""

echo "[8] 检查全局规划器输出..."
if timeout 2 rostopic echo /move_base_flex/ThetaStarPlanner/plan -n 1 2>/dev/null | grep -q "poses:"; then
    pose_count=$(timeout 2 rostopic echo /move_base_flex/ThetaStarPlanner/plan -n 1 2>/dev/null | grep -c "position:" || echo "0")
    echo "  ✅ 全局路径存在 (poses: $pose_count)"
else
    echo "  ❌ 全局规划器无输出"
    echo "     机器人不动的原因: 全局规划失败"
fi
echo ""

echo "[9] 检查局部规划器输出..."
if timeout 2 rostopic echo /move_base_flex/TebLocalPlannerROS/local_plan -n 1 2>/dev/null | grep -q "poses:"; then
    echo "  ✅ 局部路径存在"
else
    echo "  ⚠️  局部规划器无输出"
    echo "     机器人不动的原因: 局部规划失败"
fi
echo ""

echo "[10] 检查速度指令..."
cmd_vel_data=$(timeout 2 rostopic echo /cmd_vel -n 1 2>/dev/null || echo "")
if [ -n "$cmd_vel_data" ]; then
    linear_x=$(echo "$cmd_vel_data" | grep -A3 "linear:" | grep "x:" | awk '{print $2}')
    angular_z=$(echo "$cmd_vel_data" | grep -A3 "angular:" | grep "z:" | awk '{print $2}')
    echo "  ℹ️  当前速度指令:"
    echo "      linear.x: $linear_x"
    echo "      angular.z: $angular_z"
    
    if [ "$(echo "$linear_x == 0" | bc -l 2>/dev/null || echo 1)" = "1" ] && [ "$(echo "$angular_z == 0" | bc -l 2>/dev/null || echo 1)" = "1" ]; then
        echo "  ⚠️  速度为零"
        echo "     机器人不动的原因: 控制器发送零速度"
    fi
else
    echo "  ❌ 无速度指令"
    echo "     机器人不动的原因: 没有速度指令发布"
fi
echo ""

echo "=========================================="
echo " 第三部分: Costmap 和 TF 检查"
echo "=========================================="
echo ""

echo "[11] 检查 costmap 更新..."
if timeout 2 rostopic hz /ydm/global_costmap_inflated 2>&1 | grep -q "average rate"; then
    rate=$(timeout 2 rostopic hz /ydm/global_costmap_inflated 2>&1 | grep "average rate" | awk '{print $3}')
    echo "  ✅ /ydm/global_costmap_inflated 更新频率: ${rate} Hz"
else
    echo "  ❌ costmap 未更新"
    echo "     导航失败的原因: costmap 数据缺失"
fi
echo ""

echo "[12] 检查 TF 链接..."
if timeout 2 rosrun tf tf_echo map odom 2>/dev/null | grep -q "Translation"; then
    echo "  ✅ map -> odom TF 正常"
else
    echo "  ❌ map -> odom TF 断开"
    echo "     导航失败的原因: TF 链接断开"
fi

if timeout 2 rosrun tf tf_echo odom base_footprint 2>/dev/null | grep -q "Translation"; then
    echo "  ✅ odom -> base_footprint TF 正常"
else
    echo "  ❌ odom -> base_footprint TF 断开"
fi
echo ""

echo "=========================================="
echo " 第四部分: 关键参数检查"
echo "=========================================="
echo ""

echo "[13] Frontier 探索器参数..."
echo "  lethal_th: $(rosparam get /ydm_frontier_explorer/lethal_th 2>/dev/null || echo '未设置')"
echo "  free_th: $(rosparam get /ydm_frontier_explorer/free_th 2>/dev/null || echo '未设置')"
echo "  dyn_block_th: $(rosparam get /ydm_frontier_explorer/dyn_block_th 2>/dev/null || echo '未设置')"
echo "  max_yaw_change: $(rosparam get /ydm_frontier_explorer/max_yaw_change 2>/dev/null || echo '未设置')"
echo "  min_cluster_cells: $(rosparam get /ydm_frontier_explorer/min_cluster_cells 2>/dev/null || echo '未设置')"
echo ""

echo "[14] ThetaStar 规划器参数..."
echo "  unknown_ratio_max: $(rosparam get /move_base_flex/ThetaStarPlanner/unknown_ratio_max 2>/dev/null || echo '未设置')"
echo "  max_unk_run: $(rosparam get /move_base_flex/ThetaStarPlanner/max_unk_run 2>/dev/null || echo '未设置')"
echo "  lethal_th: $(rosparam get /move_base_flex/ThetaStarPlanner/lethal_th 2>/dev/null || echo '未设置')"
echo ""

echo "[15] TEB 局部规划器参数..."
echo "  max_vel_x: $(rosparam get /move_base_flex/TebLocalPlannerROS/max_vel_x 2>/dev/null || echo '未设置')"
echo "  xy_goal_tolerance: $(rosparam get /move_base_flex/TebLocalPlannerROS/xy_goal_tolerance 2>/dev/null || echo '未设置')"
echo ""

echo "=========================================="
echo " 诊断总结"
echo "=========================================="
echo ""
echo "如果目标消失："
echo "  1. 检查 selected_cluster_id 是否为 -1"
echo "  2. 检查 /ydm/frontiers 是否有数据"
echo "  3. 尝试放宽参数:"
echo "     rosparam set /ydm_frontier_explorer/lethal_th 150"
echo "     rosparam set /ydm_frontier_explorer/dyn_block_th 0.8"
echo "     rosparam set /ydm_frontier_explorer/max_yaw_change 1.57"
echo "     rosparam set /ydm_frontier_explorer/min_cluster_cells 8"
echo ""
echo "如果机器人不动："
echo "  1. 检查 /cmd_vel 是否有非零速度"
echo "  2. 检查 move_base_flex 是否有当前目标"
echo "  3. 检查 TF 链接是否完整"
echo "  4. 检查 costmap 是否正常更新"
echo ""
echo "快速修复命令:"
echo "  rosnode kill /ydm_frontier_explorer  # 重启探索器清除cooldown"
echo "  roslaunch ydm_exploration_planner ydm_exploration.launch  # 重新启动"
echo ""
