#!/bin/bash
# Diagnose costmap issues causing "Controller failed" errors

echo "=== YDM-SLAM Costmap Diagnostics ==="
echo ""

# Check if ROS is running
if ! pgrep -x "roscore" > /dev/null && ! pgrep -x "rosmaster" > /dev/null; then
    echo "ERROR: ROS is not running. Start roscore first."
    exit 1
fi

echo "1. Checking costmap topics..."
echo "---"
rostopic list | grep -E "(costmap|map)" | sort
echo ""

echo "2. Checking local costmap updates..."
echo "---"
timeout 2 rostopic hz /move_base/local_costmap/costmap 2>&1 || echo "No updates on local costmap"
echo ""

echo "3. Checking global costmap updates..."
echo "---"
timeout 2 rostopic hz /move_base/global_costmap/costmap 2>&1 || echo "No updates on global costmap"
echo ""

echo "4. Checking YDM point cloud topics..."
echo "---"
echo "Static cloud:"
timeout 2 rostopic hz /ydm/static_cloud_cam 2>&1 || echo "No static cloud"
echo ""
echo "Dynamic cloud:"
timeout 2 rostopic hz /ydm/dynamic_cloud_cam 2>&1 || echo "No dynamic cloud"
echo ""

echo "5. Checking costmap parameters..."
echo "---"
echo "Local costmap frame: $(rosparam get /move_base/local_costmap/global_frame 2>/dev/null || echo 'NOT SET')"
echo "Local costmap size: $(rosparam get /move_base/local_costmap/width 2>/dev/null || echo 'NOT SET') x $(rosparam get /move_base/local_costmap/height 2>/dev/null || echo 'NOT SET')"
echo "Local costmap resolution: $(rosparam get /move_base/local_costmap/resolution 2>/dev/null || echo 'NOT SET')"
echo "Robot base frame: $(rosparam get /move_base/local_costmap/robot_base_frame 2>/dev/null || echo 'NOT SET')"
echo ""

echo "6. Checking TF transforms..."
echo "---"
rosrun tf tf_echo map base_footprint 2>&1 | head -n 10 &
TF_PID=$!
sleep 2
kill $TF_PID 2>/dev/null
echo ""

echo "7. Checking move_base status..."
echo "---"
if rostopic list | grep -q "/move_base/status"; then
    echo "Latest goal status:"
    timeout 2 rostopic echo /move_base/status -n 1 2>&1 | grep -A 2 "status:" || echo "No status available"
else
    echo "move_base not running or no status topic"
fi
echo ""

echo "8. Checking for costmap obstacles..."
echo "---"
echo "Sampling local costmap data..."
timeout 2 rostopic echo /move_base/local_costmap/costmap -n 1 2>&1 | head -n 20 || echo "Cannot read costmap data"
echo ""

echo "9. Controller parameters..."
echo "---"
echo "Max vel x: $(rosparam get /move_base/TrajectoryPlanner/max_vel_x 2>/dev/null || echo 'NOT SET')"
echo "Min vel x: $(rosparam get /move_base/TrajectoryPlanner/min_vel_x 2>/dev/null || echo 'NOT SET')"
echo "Max vel theta: $(rosparam get /move_base/TrajectoryPlanner/max_vel_theta 2>/dev/null || echo 'NOT SET')"
echo "Sim time: $(rosparam get /move_base/TrajectoryPlanner/sim_time 2>/dev/null || echo 'NOT SET')"
echo ""

echo "=== Diagnostic Complete ==="
echo ""
echo "Common issues:"
echo "  - No costmap updates → Check if OctoMap/map server is publishing"
echo "  - TF errors → Check SLAM is running and publishing transforms"
echo "  - Empty costmap → Check point cloud topics are publishing"
echo "  - Controller failed → Check robot footprint, velocity limits, or obstacles too close"
