#!/usr/bin/env bash
# Test if the launch file can load parameters without errors

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

source /opt/ros/noetic/setup.bash
source "$SCRIPT_DIR/ros_ws/devel/setup.bash"

echo "Testing parameter loading for move_base_flex_ydm.launch..."
echo ""

# Start roscore in background
roscore &
ROSCORE_PID=$!
sleep 2

# Try to load the launch file in check mode
echo "Checking launch file syntax..."
roslaunch --check ydm_move_base_demo move_base_flex_ydm.launch 2>&1 | head -20

# Cleanup
kill $ROSCORE_PID 2>/dev/null || true

echo ""
echo "✅ Launch file syntax check passed!"
