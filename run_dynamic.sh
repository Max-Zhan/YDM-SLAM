#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

mkdir -p pcd pcd_dyn

export YDM_YOLO_MODEL_PATH="$SCRIPT_DIR/models/best.onnx"
export YDM_YOLO_EVERY=1

# FlowNet 配置
export YDM_FLOW_NET_MODEL_PATH="$SCRIPT_DIR/FastFlowNet/export/fastflownet_things3d_dynamic.onnx"
export YDM_FLOW_NET_KIND=FASTFLOWNET

# ✅ ROS 实时发布（直接发布，不需要 PCD 磁盘保存）
export YDM_ROS=1
export YDM_PCD_DUMP_DYNAMIC=0      # 关闭 PCD 磁盘保存（实时发布已涵盖）

# 调试可视化
export YDM_VIEW_DEBUG=1
export YDM_VIEW_DEBUG_EVERY=1        # 每1帧刷新一次
export YDM_VIEW_RESIDUAL_MAX=50      # Residual 归一化上限（像素）
export YDM_VIEW_FLOW_MAX=15          # Flow 归一化上限（像素）

# ✅ YDM Debug 图像保存（可选）
export YDM_VIEW_DEBUG_SAVE=0         # 0=不保存（默认），1=保存到本地
export YDM_VIEW_DEBUG_SAVE_PATH="$SCRIPT_DIR/ydm_debug"  # 保存路径
export YDM_VIEW_DEBUG_SAVE_EVERY=10  # 每N帧保存一次（避免过多文件）

# ✅ 新增：残差计算参数（这些是关键！）
export YDM_RESIDUAL_ITERATIONS=5   # 迭代次数（默认7，可调 1-20）

# ✅ 新增：残差调度与复用
export YDM_RESIDUAL_STRIDE=3
export YDM_RESIDUAL_REUSE=1
export YDM_RESIDUAL_WARP_REUSE=1
export YDM_RESIDUAL_MAX_REUSE=2
export YDM_VERIFY_USE_REUSED_MOTION=1
export YDM_DEBUG_SCHED=1

# ✅ 调试开关：需要时可手动跳过（默认开启优化）
export YDM_SKIP_POSE_OPT=${YDM_SKIP_POSE_OPT:-0}
export YDM_SKIP_LBA=${YDM_SKIP_LBA:-0}

# 抑制裂纹/闪烁：丢掉深度边缘像素 + 腐蚀有效深度区域
export YDM_DEPTH_EDGE_TH=0.20
export YDM_VALID_ERODE=1

# ✅ 新增：动态物体检测参数
export YDM_OVERLAP_DYNAMIC_TH=0.30   # YOLO 实例重叠阈值（范围 0.0-1.0）
                                      # - 计算公式: ratio = overlap / min(instance_size, motion_size)
                                      # - ratio > 0.70 → 标记为动态
                                      # - 0.5 = 宽松（更多动态物体）
                                      # - 0.9 = 严格（仅高度重叠的）
                                      # - 推荐: 0.60-0.80

export YDM_REFINE_DILATE=3           # 动态掩码膨胀核大小（像素）
                                      # - 扩展动态区域边界，确保完全覆盖
                                      # - 0 = 不膨胀（可能有遗漏边缘）
                                      # - 3 = 默认（平衡覆盖和精度）
                                      # - 5 = 激进（确保覆盖但可能过度）
                                      # - 推荐: 1-5

# ✅ 新增：调试输出
export YDM_DEBUG_DYNAMIC=1           # 启用详细日志
export YDM_VERBOSE=1                 # 启用通用调试信息

# ✅ Option B: 背景迭代剥离 + GN 位姿精修（✅ 现已启用 - 所有关键 bug 已修复！）
export YDM_BG_PEEL=1                       # 启用背景剥离模式（0=关闭，1=开启）
export YDM_BG_PEEL_ITERS=7                 # 迭代次数（DIO-SLAM 论文推荐值）
export YDM_BG_PEEL_STRIDE=4                # GN/统计采样步长（越大越快但thr更抖）
export YDM_BG_PEEL_SIGMA_SCALE=4.5         # thr = median + sigma*1.4826*MAD（更大=更"宽容"=背景更纯）
export YDM_BG_PEEL_MIN_PX=2.5              # thr 最小值（防止某些帧thr过小导致背景乱闪）
export YDM_BG_PEEL_HUBER_DELTA=5.0         # Huber鲁棒核（若你用于位姿/权重）
export YDM_BG_PEEL_MIN_INLIER_RATIO=0.3    # early stop 背景占比下限

# ✅ 新增：光流时间平滑（消除闪烁）
# 默认开启，使用 70% 历史 + 30% 当前帧的指数移动平均
# 设置 YDM_FLOW_SMOOTH=0 可关闭（调试用）
export YDM_FLOW_SMOOTH=1

# 时序稳定 - 解决单帧漏检
export YDM_REF_TEMPORAL=1
export YDM_REF_ALPHA_ON=0.40    # 检测到时快速吸收
export YDM_REF_ALPHA_OFF=0.08   # 漏检时慢衰减（关键！）
export YDM_REF_P_ON=0.60        # 静→动需要高置信度
export YDM_REF_P_OFF=0.40       # 动→静需要低置信度
export YDM_REF_TTL=2            # 允许掉2帧不消失
export YDM_REF_VOTE3=1          # 3帧多数投票

# Flow consistency - 不要抹掉动态证据
export YDM_FLOW_CONSISTENCY=1
export YDM_FLOW_CONSISTENCY_MODE=KEEP

export YDM_PIPELINE_PROFILE=1        # 启用Pipeline详细计时
export YDM_PIPELINE_PROFILE_EVERY=1 

echo "========================================"
echo "DIO-SLAM FIXED 版本配置"
echo "========================================"
echo "✅ SE(3): Sophus log/exp (数值稳定)"
echo "✅ 自动位姿方向检测 (Twc/Tcw)"
echo "✅ 严格深度有效性检查 (Z>0, finite, in-bounds)"
echo "✅ 真实背景剥离 (仅更新背景像素)"
echo "✅ FastFlowNet padding (不再 resize)"
echo "✅ 光流深度掩码 (边角噪声过滤)"
echo "✅ 光流时间平滑 (消除闪烁)"
if [ "$YDM_FLOW_CONSISTENCY" = "1" ]; then
    echo "✅ Forward-Backward 一致性检查 (已启用)"
else
    echo "⚪ Forward-Backward 一致性检查 (已禁用，可设置 YDM_FLOW_CONSISTENCY=1 启用)"
fi
echo "========================================"
echo ""

./Examples/RGB-D/rgbd_tum \
    Vocabulary/ORBvoc.txt \
    Examples/RGB-D/TUM3.yaml \
    /home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz \
    /home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz/freiburg3_walking_xyz.txt \
    "${1-}"