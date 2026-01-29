#!/usr/bin/env bash
# Simplified Gazebo TurtleBot Launch Script
# Uses centralized configuration from config/ydm_slam_gazebo.yaml

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# ========================================
# Load Configuration
# ========================================
echo "📋 Loading configuration..."
source "$SCRIPT_DIR/config/load_ydm_config.sh" gazebo

# ========================================
# ROS Setup
# ========================================
ROS_SETUP="/opt/ros/${ROS_DISTRO:-noetic}/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "❌ ROS setup not found at $ROS_SETUP"
    exit 1
fi
source "$ROS_SETUP"

# Source catkin workspace if available
if [[ -f "$SCRIPT_DIR/ros_ws/devel/setup.bash" ]]; then
    source "$SCRIPT_DIR/ros_ws/devel/setup.bash"
fi

# ========================================
# Cleanup Handler
# ========================================
cleanup() {
    if [[ -n "${SLAM_PID:-}" ]]; then
        kill "$SLAM_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT

# ========================================
# Paths
# ========================================
VOCAB_PATH="${VOCAB_PATH:-$SCRIPT_DIR/Vocabulary/ORBvoc.txt}"
SETTINGS_PATH="${SETTINGS_PATH:-$SCRIPT_DIR/Examples/RGB-D/RealSense_D435i.yaml}"

# Camera topics from config
RGB_TOPIC="${YDM_SLAM_RGB_TOPIC:-/realsense_gazebo_plugin/camera/color/image_raw}"
DEPTH_TOPIC="${YDM_SLAM_DEPTH_TOPIC:-/realsense_gazebo_plugin/camera/depth/image_raw}"
QUEUE_SIZE="${YDM_SLAM_QUEUE_SIZE:-10}"

# ========================================
# Navigation Options (can be overridden)
# ========================================
ENABLE_OCTOMAP="${ENABLE_OCTOMAP:-${YDM_NAVIGATION_ENABLE_OCTOMAP:-1}}"
FRAME_ID="${FRAME_ID:-${YDM_NAVIGATION_FRAME_ID:-map}}"
ODOM_FRAME="${ODOM_FRAME:-${YDM_NAVIGATION_ODOM_FRAME:-odom}}"
USE_YDM_INFLATED="${USE_YDM_INFLATED:-${YDM_NAVIGATION_USE_YDM_INFLATED:-0}}"
USE_TEB="${USE_TEB:-${YDM_NAVIGATION_USE_TEB:-1}}"
USE_YDM_GLOBAL_PLANNER="${USE_YDM_GLOBAL_PLANNER:-${YDM_NAVIGATION_USE_YDM_GLOBAL_PLANNER:-1}}"
USE_MOVE_BASE_FLEX="${USE_MOVE_BASE_FLEX:-${YDM_NAVIGATION_USE_MOVE_BASE_FLEX:-1}}"

# ========================================
# Display Configuration
# ========================================
echo ""
echo "========================================="
echo "YDM-SLAM Gazebo TurtleBot Configuration"
echo "========================================="
echo "RGB Topic:   $RGB_TOPIC"
echo "Depth Topic: $DEPTH_TOPIC"
echo "ROS Publishing: ${YDM_ROS_ENABLED:-0}"
echo "Transform Mode: ${YDM_ROS_TRANSFORM_MODE:-CAMERA_OPTICAL}"
echo "Depth Range: ${YDM_DEPTH_MIN_DEPTH:-0.1}m - ${YDM_DEPTH_MAX_DEPTH:-4.8}m"
echo "Dynamic Tau: ${YDM_DYNAMIC_PROB_TAU_DROP:-0.55}"
echo "========================================="
echo ""

# Check if Gazebo is running
if ! rostopic list 2>/dev/null | grep -q "$RGB_TOPIC"; then
    echo "⚠️  警告: 未检测到 $RGB_TOPIC 话题"
    echo "请确认Gazebo和TurtleBot已启动"
    echo ""
fi

# ========================================
# Launch YDM-SLAM
# ========================================
echo "启动 YDM-SLAM (后台运行)..."
$SCRIPT_DIR/Examples/ROS/rgbd_ros "$VOCAB_PATH" "$SETTINGS_PATH" \
    _rgb_topic:="$RGB_TOPIC" \
    _depth_topic:="$DEPTH_TOPIC" \
    _queue_size:="$QUEUE_SIZE" &

SLAM_PID=$!
echo "✅ YDM-SLAM 已启动 (PID: $SLAM_PID)"

# Wait for SLAM initialization
echo "等待 YDM-SLAM 初始化..."
sleep 3

if ! kill -0 $SLAM_PID 2>/dev/null; then
    echo "❌ YDM-SLAM 启动失败，请检查错误信息"
    exit 1
fi

echo "✅ YDM-SLAM 进程运行正常"

# Wait for topics to be published
echo "等待 YDM-SLAM 发布 TF 和点云话题..."
MAX_WAIT=8
WAITED=0
while [ $WAITED -lt $MAX_WAIT ]; do
    if timeout 1 rostopic echo -n 1 /ydm/camera_pose &>/dev/null; then
        echo "  ✅ camera_pose 话题发布检测到"
        if timeout 1 rostopic echo -n 1 /ydm/static_cloud_cam &>/dev/null; then
            echo "  ✅ 点云话题发布检测到"
            echo "✅ YDM-SLAM 已开始发布数据"
            break
        fi
    fi
    echo "  等待中... ($WAITED/$MAX_WAIT 秒)"
    sleep 2
    WAITED=$((WAITED + 2))
done

if [ $WAITED -ge $MAX_WAIT ]; then
    echo "⚠️  警告: YDM-SLAM 初始化超时"
    echo "   建议: 在 Gazebo 中移动机器人以触发 SLAM 初始化"
    sleep 2
fi

# ========================================
# Launch Navigation Stack
# ========================================
if [ "$ENABLE_OCTOMAP" = "1" ]; then
    echo ""
    echo "========================================="
    echo "启动导航系统"
    echo "========================================="
    echo "  • OctoMap Server"
    echo "  • move_base_flex"
    echo "  • RViz"
    echo "========================================="
    echo ""

    if rospack find ydm_octomap_bridge &>/dev/null; then
        echo "使用 ydm_all_in_one.launch..."
        echo "配置:"
        echo "  全局坐标系: ${FRAME_ID}"
        echo "  里程计坐标系: ${ODOM_FRAME}"
        echo "  使用TEB规划器: ${USE_TEB}"
        echo "  使用YDM Theta*规划器: ${USE_YDM_GLOBAL_PLANNER}"
        sleep 2

        roslaunch ydm_octomap_bridge ydm_all_in_one.launch \
            frame_id:="${FRAME_ID}" \
            odom_frame:="${ODOM_FRAME}" \
            robot_base_frame:=base_footprint \
            camera_frame:="${YDM_ROS_CAMERA_FRAME:-rgbd_camera_color_optical_frame}" \
            use_ydm_inflated:="${USE_YDM_INFLATED}" \
            use_teb:="${USE_TEB}" \
            use_ydm_global_planner:="${USE_YDM_GLOBAL_PLANNER}" \
            use_move_base_flex:="${USE_MOVE_BASE_FLEX}" \
            enable_frontier_explorer:="false"
    else
        echo "⚠️  未找到 ydm_octomap_bridge"
        echo "   提示: 运行 'cd ros_ws && catkin_make' 以获得完整功能"
    fi
else
    echo "OctoMap 已禁用，YDM-SLAM 正在运行..."
    echo "按 Ctrl+C 停止"
    wait $SLAM_PID
fi
