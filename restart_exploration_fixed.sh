#!/bin/bash
# 完整的机器人探索系统重启脚本（修复地图混乱问题）

set -e

echo "=========================================="
echo " 机器人探索系统重启（修复版）"
echo "=========================================="
echo ""

# 1. 停止所有相关节点
echo "[1/6] 停止现有节点..."
rosnode kill /ydm_frontier_explorer 2>/dev/null || true
rosnode kill /orbslam3_rgbd 2>/dev/null || true
rosnode kill /simple_goal_to_mbf 2>/dev/null || true
sleep 2
echo "✅ 旧节点已停止"
echo ""

# 2. 清除地图和costmap
echo "[2/6] 清除地图数据..."
timeout 3 rosservice call /move_base_flex/clear_costmaps "{}" 2>/dev/null || true
timeout 3 rosservice call /octomap_server/reset "{}" 2>/dev/null || true
echo "✅ 地图已清除"
echo ""

# 3. 配置YDM-SLAM环境变量（关键！）
echo "[3/6] 配置 YDM-SLAM 环境..."
export YDM_ROS=1
export YDM_YOLO_MODEL_PATH="/home/max/DynamicSLAM/YOLOv8-ORBSLAM/models/best.onnx"
export YDM_FLOW_NET_MODEL_PATH="/home/max/DynamicSLAM/YOLOv8-ORBSLAM/FastFlowNet/export/fastflownet_things3d_dynamic.onnx"
export YDM_FLOW_NET_KIND=FASTFLOWNET

# 动态概率配置
export YDM_DYNPROB_TAU_DROP=0.55
export YDM_DYN_CULL_MODE=soft
export YDM_YOLO_CONF_TH=0.5
export YDM_YOLO_NMS_TH=0.45

# 观测频率（降低以保护SLAM）
export YDM_OBS_STRIDE=3
export YDM_OBS_WARMUP_FRAMES=30

# 光流和滤波
export YDM_DEPTH_EDGE_TH=0.15
export YDM_VALID_ERODE=2
export YDM_BG_GRAD_TH=10
export YDM_FLOW_SMOOTH=1

# 时序稳定
export YDM_REF_TEMPORAL=1
export YDM_REF_ALPHA_ON=0.40
export YDM_REF_ALPHA_OFF=0.08

# 背景剥离
export YDM_BG_PEEL=1
export YDM_BG_PEEL_ITERS=5

# 可视化
export YDM_DRAW_DYNPROB=1
export YDM_VIEW_DEBUG=0

echo "✅ YDM-SLAM 环境已配置"
echo ""

# 4. 调整探索和导航参数（平衡）
echo "[4/6] 优化探索参数..."

# 角度约束（平衡保护SLAM和探索效率）
rosparam set /ydm_frontier_explorer/lambda_heading 50.0
rosparam set /ydm_frontier_explorer/max_yaw_change 1.309  # 75度
rosparam set /ydm_frontier_explorer/yaw_change_penalty_factor 100.0

# 路径约束（适度放宽）
rosparam set /ydm_frontier_explorer/unknown_ratio_max 0.40
rosparam set /ydm_frontier_explorer/max_unk_run 2.5

# TEB速度限制（降低以保护SLAM）
rosparam set /move_base_flex/TEB/max_vel_x 0.3
rosparam set /move_base_flex/TEB/max_vel_theta 0.4
rosparam set /move_base_flex/TEB/acc_lim_x 0.3
rosparam set /move_base_flex/TEB/acc_lim_theta 0.5
rosparam set /move_base_flex/TEB/min_in_place_vel_theta 0.2

# 确保使用Navfn规划器（更稳定）
rosparam set /move_base_flex/planner 'Navfn'

echo "✅ 参数已优化"
echo ""

# 5. 重启SLAM（如果需要）
echo "[5/6] 检查 SLAM 状态..."
if ! rostopic list | grep -q "/ydm/static_cloud_cam"; then
    echo "⚠️  SLAM 未运行，需要在 Gazebo 终端重启"
    echo "    或运行: YDM_ROS=1 ./run_slam_mapping.sh"
else
    echo "✅ SLAM 正在运行"
fi
echo ""

# 6. 重启探索节点
echo "[6/6] 启动探索节点..."
cd /home/max/DynamicSLAM/YOLOv8-ORBSLAM
source ros_ws/devel/setup.bash

roslaunch ydm_exploration_planner ydm_exploration.launch &
EXPLORER_PID=$!
sleep 3

if rosnode list | grep -q "ydm_frontier_explorer"; then
    echo "✅ 探索节点已启动 (PID: $EXPLORER_PID)"
else
    echo "❌ 探索节点启动失败"
    exit 1
fi

echo ""
echo "=========================================="
echo " ✅ 系统重启完成"
echo "=========================================="
echo ""
echo "关键改进:"
echo "  1. ✅ YDM动态检测已启用"
echo "  2. ✅ 光流滤波已启用"
echo "  3. ✅ 速度降低（保护SLAM）"
echo "  4. ✅ 角度约束适度（75度）"
echo "  5. ✅ 使用Navfn规划器"
echo ""
echo "监控命令:"
echo "  rostopic echo /cmd_vel  # 速度应该 < 0.3 m/s, < 0.4 rad/s"
echo "  rostopic hz /ydm/static_cloud_cam  # 应该约2-3 Hz"
echo "  rostopic echo /ydm/selected_cluster_id  # 观察目标选择"
echo "  rviz  # 查看地图质量"
echo ""
echo "如果地图仍然混乱:"
echo "  1. 降低速度: rosparam set /move_base_flex/TEB/max_vel_x 0.2"
echo "  2. 增加观测间隔: export YDM_OBS_STRIDE=5 (需要重启SLAM)"
echo "  3. 提高动态阈值: export YDM_DYNPROB_TAU_DROP=0.65"
echo ""
