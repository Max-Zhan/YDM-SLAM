#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

WS="/home/max/Dependencies/astra_plus_ws"
ROS_SETUP="/opt/ros/${ROS_DISTRO:-noetic}/setup.bash"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS setup not found at $ROS_SETUP" >&2
  exit 1
fi

source "$ROS_SETUP"
source "$WS/devel/setup.bash"

VOCAB_PATH="${VOCAB_PATH:-$SCRIPT_DIR/Vocabulary/ORBvoc.txt}"
SETTINGS_PATH="${SETTINGS_PATH:-$SCRIPT_DIR/Examples/RGB-D/Astra_Registered.yaml}"
RGB_TOPIC="${RGB_TOPIC:-/camera/rgb/image_rect_color}"
# Use rectified depth by default; override if you want hw_registered depth.
DEPTH_TOPIC="${DEPTH_TOPIC:-/camera/depth/image_rect}"
QUEUE_SIZE="${QUEUE_SIZE:-10}"
CAMERA_NS="${CAMERA_NS:-camera}"
USE_EXISTING_CAMERA="${USE_EXISTING_CAMERA:-0}"
DEVICE_ID="${DEVICE_ID:-}"

if [[ "$USE_EXISTING_CAMERA" != "1" ]]; then
  # Ensure no duplicate camera namespace is already running.
  if rosnode list 2>/dev/null | grep -q "^/${CAMERA_NS}/"; then
    echo "Found existing nodes under /${CAMERA_NS}. Killing them to avoid name conflicts." >&2
    rosnode list | grep "^/${CAMERA_NS}/" | xargs -r rosnode kill
    sleep 1
  fi

  if [[ -n "$DEVICE_ID" ]]; then
    roslaunch astra_camera astraplus.launch camera:="$CAMERA_NS" device_id:="$DEVICE_ID" &
  else
    roslaunch astra_camera astraplus.launch camera:="$CAMERA_NS" &
  fi
  LAUNCH_PID=$!

  echo "Waiting for camera to be ready..."
  sleep 3
else
  LAUNCH_PID=""
fi

# Enable dynamic object removal and optical flow processing
export YDM_BG_PEEL=1
export YDM_PROFILE=1
export YDM_PROFILE_EVERY=30
export YDM_VERBOSE=0
export YDM_DYN_CULL_MODE=${YDM_DYN_CULL_MODE:-soft}

echo ""
echo "=== YDM Configuration ==="
echo "YDM_BG_PEEL: $YDM_BG_PEEL (Optical Flow with Background Peeling)"
echo "YDM_PROFILE: $YDM_PROFILE (Performance profiling)"
echo "YDM_PROFILE_EVERY: $YDM_PROFILE_EVERY frames"
echo "========================="
echo ""

$SCRIPT_DIR/Examples/ROS/rgbd_ros "$VOCAB_PATH" "$SETTINGS_PATH" \
  _rgb_topic:="$RGB_TOPIC" \
  _depth_topic:="$DEPTH_TOPIC" \
  _queue_size:="$QUEUE_SIZE"

if [[ -n "${LAUNCH_PID}" ]]; then
  kill "${LAUNCH_PID}"
fi
