#!/usr/bin/env bash
# Complete setup for YDM-SLAM experiments in AWS Small House World
# This script launches Gazebo + YDM-SLAM + Navigation stack

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Load YDM-SLAM configuration
echo "📋 Loading YDM-SLAM configuration..."
if [[ -f "$SCRIPT_DIR/config/load_ydm_config.sh" ]]; then
    source "$SCRIPT_DIR/config/load_ydm_config.sh" gazebo
else
    echo "⚠️  Configuration file not found, using defaults"
fi

# ROS Setup
ROS_SETUP="/opt/ros/${ROS_DISTRO:-noetic}/setup.bash"
source "$ROS_SETUP"

if [[ -f "$SCRIPT_DIR/ros_ws/devel/setup.bash" ]]; then
    source "$SCRIPT_DIR/ros_ws/devel/setup.bash"
fi

# Set TurtleBot3 model
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"

# Cleanup handler
cleanup() {
    if [[ -n "${SLAM_PID:-}" ]]; then
        kill "$SLAM_PID" 2>/dev/null || true
    fi
    if [[ -n "${GAZEBO_PID:-}" ]]; then
        kill "$GAZEBO_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT

# Paths
VOCAB_PATH="${VOCAB_PATH:-$SCRIPT_DIR/Vocabulary/ORBvoc.txt}"
SETTINGS_PATH="${SETTINGS_PATH:-$SCRIPT_DIR/Examples/RGB-D/RealSense_D435i.yaml}"

# Camera topics (from turtlebot3_burger_rgbd.urdf.xacro)
RGB_TOPIC="${RGB_TOPIC:-/camera/color/image_raw}"
DEPTH_TOPIC="${DEPTH_TOPIC:-/camera/depth/image_raw}"
QUEUE_SIZE="${QUEUE_SIZE:-10}"

# Navigation options
ENABLE_OCTOMAP="${ENABLE_OCTOMAP:-1}"
FRAME_ID="${FRAME_ID:-map}"
ODOM_FRAME="${ODOM_FRAME:-odom}"
USE_YDM_INFLATED="${USE_YDM_INFLATED:-0}"
USE_TEB="${USE_TEB:-1}"
USE_YDM_GLOBAL_PLANNER="${USE_YDM_GLOBAL_PLANNER:-1}"
USE_MOVE_BASE_FLEX="${USE_MOVE_BASE_FLEX:-1}"

echo ""
echo "========================================="
echo "YDM-SLAM in AWS Small House World"
echo "========================================="
echo "World: AWS RoboMaker Small House"
echo "Robot: TurtleBot3 $TURTLEBOT3_MODEL + RealSense D435"
echo "RGB Topic: $RGB_TOPIC"
echo "Depth Topic: $DEPTH_TOPIC"
echo "========================================="
echo ""

# Step 1: Launch Gazebo in background
echo "🚀 Step 1: Launching Gazebo with Small House World..."
roslaunch aws_robomaker_small_house_world small_house_turtlebot_realsense.launch \
    x_pos:=0.0 \
    y_pos:=0.0 \
    z_pos:=0.01 \
    yaw:=0.0 \
    gui:=true &

GAZEBO_PID=$!
echo "✅ Gazebo launched (PID: $GAZEBO_PID)"

# Wait for Gazebo to start
echo "⏳ Waiting for Gazebo to initialize..."
sleep 10

# Check if camera topics are available
echo "🔍 Checking camera topics..."
MAX_WAIT=20
WAITED=0
while [ $WAITED -lt $MAX_WAIT ]; do
    if rostopic list 2>/dev/null | grep -q "$RGB_TOPIC"; then
        echo "✅ Camera topics detected"
        break
    fi
    echo "  Waiting for camera topics... ($WAITED/$MAX_WAIT)"
    sleep 2
    WAITED=$((WAITED + 2))
done

if [ $WAITED -ge $MAX_WAIT ]; then
    echo "❌ Camera topics not found after ${MAX_WAIT}s"
    echo "   Please check Gazebo and RealSense plugin"
    exit 1
fi

# Step 2: Launch YDM-SLAM
echo ""
echo "🚀 Step 2: Launching YDM-SLAM..."
$SCRIPT_DIR/Examples/ROS/rgbd_ros "$VOCAB_PATH" "$SETTINGS_PATH" \
    _rgb_topic:="$RGB_TOPIC" \
    _depth_topic:="$DEPTH_TOPIC" \
    _queue_size:="$QUEUE_SIZE" &

SLAM_PID=$!
echo "✅ YDM-SLAM launched (PID: $SLAM_PID)"

# Wait for SLAM initialization
echo "⏳ Waiting for YDM-SLAM to initialize..."
sleep 5

if ! kill -0 $SLAM_PID 2>/dev/null; then
    echo "❌ YDM-SLAM failed to start"
    exit 1
fi

# Wait for SLAM to publish topics
echo "🔍 Waiting for SLAM topics..."
MAX_WAIT=15
WAITED=0
while [ $WAITED -lt $MAX_WAIT ]; do
    if timeout 1 rostopic echo -n 1 /ydm/camera_pose &>/dev/null; then
        echo "✅ SLAM is publishing"
        break
    fi
    echo "  Waiting... ($WAITED/$MAX_WAIT)"
    sleep 2
    WAITED=$((WAITED + 2))
done

# Step 3: SLAM Initialization (360° rotation)
echo ""
echo "🔄 Step 3: SLAM Initialization (360° rotation)"
echo "   This creates the initial map for frontier detection..."
sleep 2

# Rotate 360 degrees to initialize SLAM and build initial map
rostopic pub -1 /cmd_vel geometry_msgs/Twist \
    "linear: {x: 0.0, y: 0.0, z: 0.0}
angular: {x: 0.0, y: 0.0, z: 0.4}" &

echo "   Rotating... (16 seconds)"
sleep 16

# Stop rotation
rostopic pub -1 /cmd_vel geometry_msgs/Twist \
    "linear: {x: 0.0, y: 0.0, z: 0.0}
angular: {x: 0.0, y: 0.0, z: 0.0}"

echo "✅ SLAM initialized"
sleep 2

# Step 4: Launch Navigation (optional)
if [ "$ENABLE_OCTOMAP" = "1" ]; then
    echo ""
    echo "🚀 Step 4: Launching Navigation Stack..."
    sleep 2

    if rospack find ydm_octomap_bridge &>/dev/null; then
        roslaunch ydm_octomap_bridge ydm_all_in_one.launch \
            frame_id:="${FRAME_ID}" \
            odom_frame:="${ODOM_FRAME}" \
            robot_base_frame:=base_footprint \
            camera_frame:="realsense_color_optical_frame" \
            use_ydm_inflated:="${USE_YDM_INFLATED}" \
            use_teb:="${USE_TEB}" \
            use_ydm_global_planner:="${USE_YDM_GLOBAL_PLANNER}" \
            use_move_base_flex:="${USE_MOVE_BASE_FLEX}" \
            enable_frontier_explorer:="false"
    else
        echo "⚠️  ydm_octomap_bridge not found, skipping navigation"
        echo "   YDM-SLAM is running. Press Ctrl+C to stop."
        wait $SLAM_PID
    fi
else
    echo ""
    echo "✅ Setup complete!"
    echo "   Gazebo: Running"
    echo "   YDM-SLAM: Running"
    echo "   Press Ctrl+C to stop"
    wait $SLAM_PID
fi
