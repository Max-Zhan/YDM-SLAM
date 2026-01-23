#!/bin/bash
# YDM-SLAM OctoMap/Costmap 快速测试脚本

set -e

echo "========================================"
echo "YDM-SLAM OctoMap/Costmap 集成测试"
echo "========================================"
echo ""

# 检查环境
if ! command -v roscore &> /dev/null; then
    echo "错误: 未找到ROS，请先source ROS环境"
    echo "  source /opt/ros/noetic/setup.bash"
    exit 1
fi

if [ ! -f "./run_dynamic.sh" ]; then
    echo "错误: 请在YOLOv8-ORBSLAM根目录下运行此脚本"
    exit 1
fi

echo "测试步骤："
echo "1. 启动 roscore（另一终端）"
echo "2. 运行 YDM-SLAM（另一终端）: ./run_dynamic.sh"
echo "3. 启动 OctoMap Server（本脚本）"
echo ""

read -p "是否已启动 roscore 和 YDM-SLAM? (y/n) " -n 1 -r
echo
if [[ ! $REPLY =~ ^[Yy]$ ]]; then
    echo "请先启动 roscore 和 YDM-SLAM，然后重新运行此脚本"
    exit 1
fi

echo ""
echo "检查话题是否发布..."
timeout 3 rostopic echo /ydm/static_cloud_cam -n 1 > /dev/null 2>&1 || {
    echo "警告: 未检测到 /ydm/static_cloud_cam 话题"
    echo "请确认 YDM-SLAM 已启动并设置 YDM_ROS=1"
}

echo ""
echo "启动 OctoMap Server..."
roslaunch ros_ws/octomap_server.launch &
OCTOMAP_PID=$!

echo ""
echo "=========================================="
echo "OctoMap Server 已启动 (PID: $OCTOMAP_PID)"
echo "=========================================="
echo ""
echo "可用话题:"
echo "  /ydm/octomap_binary         - OctoMap二进制格式"
echo "  /ydm/octomap_full           - OctoMap完整格式"
echo "  /ydm/octomap_occupied       - 占据体素可视化"
echo "  /ydm/octomap_free           - 自由体素可视化"
echo "  /ydm/projected_map          - 2D投影地图"
echo ""
echo "在RViz中添加以下可视化:"
echo "  Add -> MarkerArray -> Topic: /ydm/octomap_occupied"
echo "  Add -> Map -> Topic: /ydm/projected_map"
echo ""
echo "按 Ctrl+C 停止..."
echo ""

# 等待中断
trap "echo ''; echo '停止OctoMap Server...'; kill $OCTOMAP_PID 2>/dev/null; exit 0" SIGINT SIGTERM
wait $OCTOMAP_PID
