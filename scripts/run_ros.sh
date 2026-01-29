#!/usr/bin/env bash
set -euo pipefail

# YDM-SLAM ROS集成启动脚本
# 支持两种模式：
#   1. 仅启动ROS可视化栈（需要另一终端运行YDM-SLAM）
#   2. 一键启动YDM-SLAM + OctoMap/Costmap（推荐）
#
# 用法示例：
#   ./run_ros.sh                          # 仅启动ROS栈（默认）
#   ./run_ros.sh --with-slam              # 一键启动SLAM + ROS栈
#   ./run_ros.sh --octomap-only           # 仅启动OctoMap（不启动move_base）
#   FRAME_ID=map ./run_ros.sh             # 自定义frame_id

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

log() { echo "[run_ros] $*"; }

die() {
  echo "[run_ros][ERROR] $*" >&2
  exit 1
}

# ========================================
# 解析命令行参数
# ========================================
WITH_SLAM=0
OCTOMAP_ONLY=0
ENABLE_MOVE_BASE=1

for arg in "$@"; do
  case "$arg" in
    --with-slam)
      WITH_SLAM=1
      shift
      ;;
    --octomap-only)
      OCTOMAP_ONLY=1
      ENABLE_MOVE_BASE=0
      shift
      ;;
    --help|-h)
      echo "用法: $0 [选项]"
      echo ""
      echo "选项:"
      echo "  --with-slam        一键启动YDM-SLAM + ROS栈"
      echo "  --octomap-only     仅启动OctoMap（不启动move_base）"
      echo "  --help, -h         显示此帮助信息"
      echo ""
      echo "环境变量:"
      echo "  FRAME_ID           地图坐标系（默认: map）"
      echo "  ROBOT_BASE_FRAME   机器人基座坐标系（默认: camera）"
      echo "  WAIT_SECS          等待TF的超时时间（默认: 10）"
      exit 0
      ;;
  esac
done

# ========================================
# YDM-SLAM 动态概率配置（与run_dynamic.sh同步）
# ========================================
if [[ "$WITH_SLAM" == "1" ]]; then
  log "配置YDM-SLAM环境变量..."
  
  export YDM_YOLO_MODEL_PATH="$SCRIPT_DIR/models/best.onnx"
  export YDM_FORCE_YOLO_ONLY_FRAMES=0
  
  # 低频观测（统一步长）
  export YDM_OBS_STRIDE=2
  export YDM_OBS_WARMUP_FRAMES=30
  export YDM_VERIFY_DEBUG_ONLY=1
  
  # YOLO 阈值
  export YDM_YOLO_CONF_TH=0.5
  export YDM_YOLO_NMS_TH=0.45
  export YDM_YOLO_MASK_TH=0.5
  
  # FlowNet 配置
  export YDM_FLOW_NET_MODEL_PATH="$SCRIPT_DIR/FastFlowNet/export/fastflownet_things3d_dynamic.onnx"
  export YDM_FLOW_NET_KIND=FASTFLOWNET
  
  # ROS 实时发布
  export YDM_ROS=1
  export YDM_PCD_DUMP_DYNAMIC=0
  
  # 动态概率可视化
  export YDM_DRAW_DYNPROB=${YDM_DRAW_DYNPROB:-1}
  export YDM_DYN_CULL_MODE=${YDM_DYN_CULL_MODE:-soft}
  export YDM_DYNPROB_TAU_DROP=0.55
  
  # 动态概率日志
  export YDM_DYNPROB_LOG=${YDM_DYNPROB_LOG:-1}
  export YDM_DYNPROB_MASK_STATS=${YDM_DYNPROB_MASK_STATS:-1}
  
  # ROS 坐标系转换模式
  export YDM_ROS_TRANSFORM_MODE=${YDM_ROS_TRANSFORM_MODE:-CAMERA_OPTICAL}
  
  # 调试可视化
  export YDM_VIEW_DEBUG=1
  export YDM_VIEW_DEBUG_EVERY=1
  
  # 残差计算参数
  export YDM_RESIDUAL_ITERATIONS=5
  export YDM_RESIDUAL_REUSE=1
  export YDM_RESIDUAL_WARP_REUSE=1
  export YDM_RESIDUAL_MAX_REUSE=1
  export YDM_VERIFY_USE_REUSED_MOTION=1
  
  # 深度过滤
  export YDM_DEPTH_EDGE_TH=0.15
  export YDM_VALID_ERODE=2
  export YDM_BG_GRAD_TH=10
  
  # 动态物体检测参数
  export YDM_OVERLAP_DYNAMIC_TH=0.2
  export YDM_REFINE_DILATE=7
  
  # 背景剥离
  export YDM_BG_PEEL=1
  export YDM_BG_PEEL_ITERS=5
  export YDM_BG_PEEL_STRIDE=4
  export YDM_BG_PEEL_SIGMA_SCALE=6
  export YDM_BG_PEEL_MIN_PX=3.0
  
  # 光流平滑
  export YDM_FLOW_SMOOTH=1
  
  # 时序稳定
  export YDM_REF_TEMPORAL=1
  export YDM_REF_ALPHA_ON=0.40
  export YDM_REF_ALPHA_OFF=0.08
  
  # 性能计时
  export YDM_PERF_TIMING=1
  export YDM_FLOWNET_ASYNC=1
  
  log "✅ YDM-SLAM 环境变量已配置"
fi

# ========================================
# 1) Source ROS
# ========================================
if [[ -z "${ROS_DISTRO:-}" ]]; then
  if [[ -f /opt/ros/noetic/setup.bash ]]; then
    export ROS_DISTRO=noetic
  elif [[ -f /opt/ros/melodic/setup.bash ]]; then
    export ROS_DISTRO=melodic
  else
    die "ROS_DISTRO is not set and no /opt/ros/noetic or /opt/ros/melodic found. Please: source /opt/ros/<distro>/setup.bash"
  fi
fi

ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
[[ -f "$ROS_SETUP" ]] || die "ROS setup not found: $ROS_SETUP"
# shellcheck disable=SC1090
source "$ROS_SETUP"

command -v roscore >/dev/null 2>&1 || die "roscore not found (did you install ROS1 and source it?)"
command -v roslaunch >/dev/null 2>&1 || die "roslaunch not found (did you install ROS1 and source it?)"

# ========================================
# 2) 检查并启动roscore
# ========================================
if ! pgrep -x "roscore" > /dev/null; then
  log "roscore 未运行，正在启动..."
  roscore &
  ROSCORE_PID=$!
  sleep 2
  log "✅ roscore 已启动 (PID: $ROSCORE_PID)"
else
  log "✅ roscore 已在运行"
fi

# ========================================
# 3) Source catkin workspace overlay
# ========================================
CATKIN_SETUP="$SCRIPT_DIR/ros_ws/devel/setup.bash"
if [[ -f "$CATKIN_SETUP" ]]; then
  # shellcheck disable=SC1090
  source "$CATKIN_SETUP"
  log "✅ Catkin workspace sourced"
else
  log "⚠️  Catkin overlay not found (不影响基础功能)"
  log "   如需move_base demo，请先编译: cd ros_ws && catkin_make"
fi

# ========================================
# 4) 启动 YDM-SLAM（如果 --with-slam）
# ========================================
if [[ "$WITH_SLAM" == "1" ]]; then
  log "启动 YDM-SLAM（后台运行）..."
  
  # 选择数据集（可通过环境变量配置）
  DATASET_PATH="${DATASET_PATH:-/home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz}"
  ASSOC_FILE="${ASSOC_FILE:-$DATASET_PATH/freiburg3_walking_xyz.txt}"
  VOCAB_PATH="$SCRIPT_DIR/Vocabulary/ORBvoc.txt"
  CONFIG_PATH="$SCRIPT_DIR/Examples/RGB-D/TUM3.yaml"
  
  if [[ ! -d "$DATASET_PATH" ]]; then
    die "数据集路径不存在: $DATASET_PATH"
  fi
  
  if [[ ! -f "$ASSOC_FILE" ]]; then
    die "关联文件不存在: $ASSOC_FILE"
  fi
  
  log "数据集: $DATASET_PATH"
  log "配置: $CONFIG_PATH"
  
  # 启动SLAM（后台）
  "$SCRIPT_DIR/Examples/RGB-D/rgbd_tum" \
    "$VOCAB_PATH" \
    "$CONFIG_PATH" \
    "$DATASET_PATH" \
    "$ASSOC_FILE" &
  
  SLAM_PID=$!
  log "✅ YDM-SLAM 已启动 (PID: $SLAM_PID)"
  
  # 等待SLAM初始化
  sleep 3
fi

# ========================================
# 5) 启动 OctoMap Server（如果需要）
# ========================================
if [[ "$OCTOMAP_ONLY" == "1" ]] || [[ "$ENABLE_MOVE_BASE" == "0" ]]; then
  if [[ -f "$SCRIPT_DIR/ros_ws/octomap_server.launch" ]]; then
    log "启动 OctoMap Server..."
    exec roslaunch "$SCRIPT_DIR/ros_ws/octomap_server.launch"
  else
    die "未找到 octomap_server.launch，请检查 ros_ws/ 目录"
  fi
fi

# ========================================
# 6) 启动完整ROS栈（OctoMap + move_base）
# ========================================
# ========================================
# 6) 启动完整ROS栈（OctoMap + move_base）
# ========================================
FRAME_ID="${FRAME_ID:-map}"
ROBOT_BASE_FRAME="${ROBOT_BASE_FRAME:-base_footprint}"

# Optional: wait for SLAM to start publishing TF/PointCloud2 before launching costmaps.
WAIT_FOR_TF="${WAIT_FOR_TF:-1}"
WAIT_SECS="${WAIT_SECS:-10}"

log "=========================================="
log "ROS_DISTRO=${ROS_DISTRO}"
log "frame_id=${FRAME_ID}"
log "robot_base_frame=${ROBOT_BASE_FRAME}"
log "=========================================="

if [[ "$WITH_SLAM" == "0" ]]; then
  log "提示: 请在另一终端运行 YDM-SLAM:"
  log "  YDM_ROS=1 ./run_dynamic.sh"
fi

if [[ "$WAIT_FOR_TF" == "1" ]]; then
  log "等待 SLAM TF (${FRAME_ID} -> ${ROBOT_BASE_FRAME}) 和 /ydm/static_cloud_cam ..."
  start_ts=$(date +%s)
  while true; do
    now_ts=$(date +%s)
    if (( now_ts - start_ts >= WAIT_SECS )); then
      echo "[run_ros][WARN] 等待超时。move_base costmaps 可能在 SLAM 发布 TF 前报警。" >&2
      echo "[run_ros][WARN] 快速检查:" >&2
      echo "  - SLAM 是否以 YDM_ROS=1 运行?" >&2
      echo "  - YDM 是否以 YDM_WITH_ROS=1 编译?" >&2
      echo "  - rostopic list | grep -E 'ydm|tf'" >&2
      break
    fi

    have_cloud=0
    if rostopic list 2>/dev/null | grep -q '^/ydm/static_cloud_cam$'; then
      have_cloud=1
    fi

    have_tf=0
    if command -v timeout >/dev/null 2>&1; then
      if timeout 0.8s rosrun tf tf_echo "$FRAME_ID" "$ROBOT_BASE_FRAME" >/dev/null 2>&1; then
        have_tf=1
      fi
    else
      # Fallback: only check /tf topic exists (less strict).
      if rostopic list 2>/dev/null | grep -q '^/tf$'; then
        have_tf=1
      fi
    fi

    if [[ "$have_cloud" == "1" && "$have_tf" == "1" ]]; then
      log "✅ 检测到 /ydm/static_cloud_cam 和 TF (${FRAME_ID} -> ${ROBOT_BASE_FRAME})"
      break
    fi

    sleep 0.5
  done
fi

# ========================================
# 7) 启动 ROS 可视化栈
# ========================================

# 检查是否有catkin workspace的launch文件
if [[ -f "$CATKIN_SETUP" ]] && rospack find ydm_octomap_bridge &>/dev/null; then
  log "启动 ydm_octomap_bridge/ydm_all_in_one.launch..."
  exec roslaunch ydm_octomap_bridge ydm_all_in_one.launch \
    frame_id:="$FRAME_ID" \
    robot_base_frame:="$ROBOT_BASE_FRAME" \
    "$@"
else
  log "⚠️  未找到 ydm_octomap_bridge 包，使用简化版OctoMap启动"
  
  if [[ -f "$SCRIPT_DIR/ros_ws/octomap_server.launch" ]]; then
    log "启动 OctoMap Server..."
    exec roslaunch "$SCRIPT_DIR/ros_ws/octomap_server.launch"
  else
    die "未找到任何可用的 launch 文件"
  fi
fi
