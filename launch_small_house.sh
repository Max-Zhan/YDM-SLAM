#!/usr/bin/env bash
# Launch AWS Small House World with TurtleBot3 + RealSense for YDM-SLAM experiments

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# ROS Setup
ROS_SETUP="/opt/ros/${ROS_DISTRO:-noetic}/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "❌ ROS setup not found at $ROS_SETUP"
    exit 1
fi
source "$ROS_SETUP"

# Source catkin workspace
if [[ -f "$SCRIPT_DIR/ros_ws/devel/setup.bash" ]]; then
    source "$SCRIPT_DIR/ros_ws/devel/setup.bash"
fi

# Set TurtleBot3 model
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"

echo ""
echo "========================================="
echo "AWS Small House World + TurtleBot3"
echo "========================================="
echo "TurtleBot3 Model: $TURTLEBOT3_MODEL"
echo "World: AWS RoboMaker Small House"
echo "========================================="
echo ""

# Check if package exists
if ! rospack find aws_robomaker_small_house_world &>/dev/null; then
    echo "❌ aws_robomaker_small_house_world package not found"
    echo "   Please build the workspace: cd ros_ws && catkin_make"
    exit 1
fi

# Launch Gazebo with Small House World + TurtleBot + RealSense
echo "🚀 Launching Gazebo..."
roslaunch aws_robomaker_small_house_world small_house_turtlebot_realsense.launch \
    x_pos:=0.0 \
    y_pos:=0.0 \
    z_pos:=0.01 \
    yaw:=0.0 \
    gui:=true
