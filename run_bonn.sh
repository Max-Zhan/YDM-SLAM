#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

mkdir -p pcd pcd_dyn

# ========== 数据集路径配置 ==========
DATASET_PATH="${1:-/home/max/Dataset/Bonn/rgbd_bonn_balloon}"
export YDM_YOLO_MODEL_PATH="$SCRIPT_DIR/models/yolo11s-seg.onnx"
export YDM_YOLO_EVERY=1
ASSOC_FILE="$DATASET_PATH/associations.txt"

if [ ! -d "$DATASET_PATH" ]; then
    echo "错误: 数据集路径不存在: $DATASET_PATH"
    echo "用法: ./run_bonn.sh [数据集路径]"
    echo "示例: ./run_bonn.sh /home/max/Dataset/Bonn/rgbd_bonn_balloon"
    exit 1
fi

if [ ! -f "$ASSOC_FILE" ]; then
    echo "错误: associations.txt 不存在: $ASSOC_FILE"
    echo "请先生成 associations.txt 文件"
    exit 1
fi

# FlowNet 配置
export YDM_FLOW_NET_MODEL_PATH="$SCRIPT_DIR/FastFlowNet/export/fastflownet_things3d_dynamic.onnx"
export YDM_FLOW_NET_KIND=FASTFLOWNET

# ✅ ROS 实时发布
export YDM_ROS=1
export YDM_PCD_DUMP_DYNAMIC=0

# 调试可视化
export YDM_VIEW_DEBUG=1
export YDM_VIEW_DEBUG_EVERY=1
export YDM_VIEW_RESIDUAL_MAX=50
export YDM_VIEW_FLOW_MAX=15

# ✅ YDM Debug 图像保存（可选）
export YDM_VIEW_DEBUG_SAVE=1         # 0=不保存（默认），1=保存到本地
export YDM_VIEW_DEBUG_SAVE_PATH="$SCRIPT_DIR/ydm_debug"  # 保存路径
export YDM_VIEW_DEBUG_SAVE_EVERY=10  # 每N帧保存一次（避免过多文件）

# 残差计算参数
export YDM_RESIDUAL_ITERATIONS=5

# 残差调度与复用
export YDM_RESIDUAL_STRIDE=3
export YDM_RESIDUAL_REUSE=1
export YDM_RESIDUAL_WARP_REUSE=1
export YDM_RESIDUAL_MAX_REUSE=2
export YDM_VERIFY_USE_REUSED_MOTION=1
export YDM_DEBUG_SCHED=1

# 调试开关
export YDM_SKIP_POSE_OPT=${YDM_SKIP_POSE_OPT:-0}
export YDM_SKIP_LBA=${YDM_SKIP_LBA:-0}

# 深度边缘抑制
export YDM_DEPTH_EDGE_TH=0.20
export YDM_VALID_ERODE=1

# 动态物体检测
export YDM_OVERLAP_DYNAMIC_TH=0.20
export YDM_REFINE_DILATE=3

# 调试输出
export YDM_DEBUG_DYNAMIC=1
export YDM_VERBOSE=1

# Option B: 背景迭代剥离
export YDM_BG_PEEL=1
export YDM_BG_PEEL_ITERS=7
export YDM_BG_PEEL_STRIDE=4
export YDM_BG_PEEL_SIGMA_SCALE=2.5
export YDM_BG_PEEL_MIN_PX=1.5
export YDM_BG_PEEL_HUBER_DELTA=5.0
export YDM_BG_PEEL_MIN_INLIER_RATIO=0.3

# 光流时间平滑
export YDM_FLOW_SMOOTH=0

# ✅ 时序稳定 - 解决单帧漏检
export YDM_REF_TEMPORAL=1
export YDM_REF_ALPHA_ON=0.40
export YDM_REF_ALPHA_OFF=0.08
export YDM_REF_P_ON=0.60
export YDM_REF_P_OFF=0.40
export YDM_REF_TTL=2
export YDM_REF_VOTE3=1

# Flow consistency - 保留动态证据
export YDM_FLOW_CONSISTENCY=1
export YDM_FLOW_CONSISTENCY_MODE=KEEP


echo "========================================"
echo "Bonn RGB-D Dynamic Dataset"
echo "========================================"
echo "数据集路径: $DATASET_PATH"
echo "关联文件:   $ASSOC_FILE"
echo ""
echo "✅ 时序稳定 (YDM_REF_TEMPORAL=1)"
echo "✅ Flow Consistency Mode: KEEP"
echo "✅ 背景剥离 (YDM_BG_PEEL=1)"
echo "========================================"
echo ""

./Examples/RGB-D/rgbd_tum \
    Vocabulary/ORBvoc.txt \
    Examples/RGB-D/Bonn.yaml \
    "$DATASET_PATH" \
    "$ASSOC_FILE" \
    "${2:-}"
