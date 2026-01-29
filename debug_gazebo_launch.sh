#!/usr/bin/env bash
# Debug script to check what's happening with the launch

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "=== Checking ROS environment ==="
source /opt/ros/noetic/setup.bash
if [[ -f "$SCRIPT_DIR/ros_ws/devel/setup.bash" ]]; then
    source "$SCRIPT_DIR/ros_ws/devel/setup.bash"
    echo "✅ ROS workspace sourced"
else
    echo "❌ ROS workspace not found"
    exit 1
fi

echo ""
echo "=== Checking if Gazebo is running ==="
if rostopic list 2>/dev/null | grep -q "/realsense_gazebo_plugin"; then
    echo "✅ Gazebo topics detected"
    rostopic list | grep realsense
else
    echo "❌ Gazebo not running or topics not available"
    echo "Please start Gazebo first with:"
    echo "  roslaunch turtlebot3_gazebo turtlebot3_world.launch"
    exit 1
fi

echo ""
echo "=== Checking if YDM-SLAM is running ==="
if pgrep -f "rgbd_ros" > /dev/null; then
    echo "✅ YDM-SLAM process found"
    PID=$(pgrep -f "rgbd_ros")
    echo "   PID: $PID"
else
    echo "❌ YDM-SLAM not running"
fi

echo ""
echo "=== Checking YDM topics ==="
if timeout 2 rostopic list 2>/dev/null | grep -q "/ydm/"; then
    echo "✅ YDM topics found:"
    rostopic list | grep "/ydm/" | head -10
else
    echo "❌ No YDM topics detected"
    echo "   SLAM may not be initialized yet"
fi

echo ""
echo "=== Checking if RViz is running ==="
if pgrep -f "rviz" > /dev/null; then
    echo "✅ RViz process found"
    PID=$(pgrep -f "rviz")
    echo "   PID: $PID"
else
    echo "❌ RViz not running"
fi

echo ""
echo "=== Checking if exploration planner is running ==="
if pgrep -f "ydm_exploration" > /dev/null; then
    echo "✅ Exploration planner found"
else
    echo "❌ Exploration planner not running"
fi

echo ""
echo "=== Checking roslaunch processes ==="
ps aux | grep roslaunch | grep -v grep
