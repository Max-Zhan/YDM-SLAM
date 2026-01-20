#!/usr/bin/env bash
# 测试新的性能计时系统
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

mkdir -p pcd pcd_dyn

# 启用新的性能计时系统
export YDM_PERF_TIMING=1              # 启用详细计时
export YDM_PERF_TIMING_WINDOW=10      # 每10帧统计一次

# YOLO 配置
export YDM_YOLO_MODEL_PATH="$SCRIPT_DIR/models/best.onnx"
export YDM_YOLO_CONF_TH=0.5
export YDM_YOLO_NMS_TH=0.45
export YDM_YOLO_MASK_TH=0.5

# FlowNet 配置
export YDM_FLOW_NET_MODEL_PATH="$SCRIPT_DIR/FastFlowNet/export/fastflownet_things3d_dynamic.onnx"
export YDM_FLOW_NET_KIND=FASTFLOWNET

# 启用异步FlowNet（新功能！）
export YDM_FLOWNET_ASYNC=1

# ROS 发布
export YDM_ROS=1
export YDM_PCD_DUMP_DYNAMIC=0

# 背景剥离
export YDM_BG_PEEL=1
export YDM_BG_PEEL_ITERS=7
export YDM_BG_PEEL_STRIDE=4
export YDM_BG_PEEL_SIGMA_SCALE=6
export YDM_BG_PEEL_MIN_PX=3.0
export YDM_BG_PEEL_HUBER_DELTA=5.0
export YDM_BG_PEEL_MIN_INLIER_RATIO=0.3

# 时序稳定
export YDM_REF_TEMPORAL=1
export YDM_REF_ALPHA_ON=0.40
export YDM_REF_ALPHA_OFF=0.08
export YDM_REF_P_ON=0.60
export YDM_REF_P_OFF=0.40
export YDM_REF_TTL=2
export YDM_REF_VOTE3=1

# 其他优化
export YDM_RESIDUAL_STRIDE=3
export YDM_RESIDUAL_REUSE=1
export YDM_RESIDUAL_WARP_REUSE=1
export YDM_RESIDUAL_MAX_REUSE=2
export YDM_VERIFY_USE_REUSED_MOTION=1

# 禁用旧的pipeline profiling
export YDM_PIPELINE_PROFILE=0

echo ""
echo "========================================="
echo "Performance Timing Test"
echo "========================================="
echo "YDM_PERF_TIMING: $YDM_PERF_TIMING"
echo "YDM_PERF_TIMING_WINDOW: $YDM_PERF_TIMING_WINDOW"
echo "YDM_FLOWNET_ASYNC: $YDM_FLOWNET_ASYNC"
echo "YDM_BG_PEEL: $YDM_BG_PEEL"
echo "========================================="
echo ""
echo "Watch for performance statistics every 10 frames:"
echo "  - [PERF] Total: XX.XXms (avg over 10 frames)"
echo "  - Breakdown: YOLO, ORB, FlowNet, Verify, Pose, Track"
echo ""

./Examples/RGB-D/rgbd_tum \
    Vocabulary/ORBvoc.txt \
    Examples/RGB-D/TUM3.yaml \
    /home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz \
    /home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz/freiburg3_walking_xyz.txt
