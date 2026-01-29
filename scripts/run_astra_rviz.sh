#!/usr/bin/env bash
set -euo pipefail

WS="/home/max/Dependencies/astra_plus_ws"
ROS_SETUP="/opt/ros/${ROS_DISTRO:-noetic}/setup.bash"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS setup not found at $ROS_SETUP" >&2
  exit 1
fi

source "$ROS_SETUP"
source "$WS/devel/setup.bash"

roslaunch astra_camera astraplus.launch &
LAUNCH_PID=$!

sleep 2

rviz -d "$WS/src/ros_astra_camera-master/launch/depth_camera.rviz"

kill $LAUNCH_PID
