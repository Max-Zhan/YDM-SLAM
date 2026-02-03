#!/bin/bash
# 测试新的角度约束探索规划器

set -e

echo "=========================================="
echo " 角度约束探索规划器测试脚本"
echo "=========================================="
echo ""

# 检查参数是否正确加载
echo "[1/4] 检查参数配置..."
rosparam load /home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws/src/ydm_exploration_planner/config/exploration.yaml /ydm_frontier_explorer 2>/dev/null || true

# 验证关键参数
echo "  - lambda_heading: $(rosparam get /ydm_frontier_explorer/lambda_heading 2>/dev/null || echo '未加载，使用默认60.0')"
echo "  - max_yaw_change: $(rosparam get /ydm_frontier_explorer/max_yaw_change 2>/dev/null || echo '未加载，使用默认1.047 (60度)')"  
echo "  - yaw_change_penalty_factor: $(rosparam get /ydm_frontier_explorer/yaw_change_penalty_factor 2>/dev/null || echo '未加载，使用默认150.0')"
echo "  - enable_path_smoothing: $(rosparam get /ydm_frontier_explorer/enable_path_smoothing 2>/dev/null || echo '未加载，使用默认true')"
echo "  - path_smooth_iterations: $(rosparam get /ydm_frontier_explorer/path_smooth_iterations 2>/dev/null || echo '未加载，使用默认5')"
echo ""

echo "[2/4] 检查编译结果..."
if [ -f "/home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws/devel/lib/ydm_exploration_planner/ydm_frontier_explorer" ]; then
    echo "  ✓ ydm_frontier_explorer 已成功编译"
else
    echo "  ✗ ydm_frontier_explorer 未找到，请先运行 catkin_make"
    exit 1
fi
echo ""

echo "[3/4] 测试建议..."
echo "  运行以下命令进行实际测试："
echo ""
echo "  # 终端1: 启动SLAM + 导航"
echo "  ./scripts/run_ros.sh --with-slam"
echo ""
echo "  # 终端2: 监控目标选择 (查看角度变化)"
echo "  rostopic echo /ydm_frontier_explorer/selected_goal | grep -A5 position"
echo ""
echo "  # 终端3: 监控ORB-SLAM状态"
echo "  rostopic echo /orb_slam3/tracking_state"
echo ""
echo "  # 终端4: 记录角速度"
echo "  rostopic echo /cmd_vel | grep angular"
echo ""

echo "[4/4] 预期效果..."
echo "  ✓ 每次goal切换时，yaw变化应 < 90度"
echo "  ✓ 机器人角速度应 < 0.5 rad/s (~28度/秒)"
echo "  ✓ ORB-SLAM跟踪状态保持 'Tracking: OK'"
echo "  ✓ 特征点数量稳定在 100+"
echo "  ✓ 点云建图质量显著改善"
echo ""

echo "=========================================="
echo "参数调优提示："
echo "=========================================="
echo ""
echo "如果SLAM仍然丢帧："
echo "  rosparam set /ydm_frontier_explorer/lambda_heading 80.0"
echo "  rosparam set /ydm_frontier_explorer/max_yaw_change 0.785"
echo ""
echo "如果探索过于保守："
echo "  rosparam set /ydm_frontier_explorer/lambda_heading 40.0"
echo "  rosparam set /ydm_frontier_explorer/max_yaw_change 1.309"
echo ""
echo "=========================================="
echo "详细说明请查看: SLAM_ROTATION_FIX.md"
echo "=========================================="
