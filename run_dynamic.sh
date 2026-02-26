#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

mkdir -p pcd pcd_dyn

export YDM_YOLO_MODEL_PATH="$SCRIPT_DIR/models/best.onnx"

export YDM_FORCE_YOLO_ONLY_FRAMES=0

# 低频观测（统一步长）
export YDM_OBS_STRIDE=3
export YDM_OBS_WARMUP_FRAMES=0

export YDM_VERIFY_DEBUG_ONLY=0

# YOLO 阈值
export YDM_YOLO_CONF_TH=0.5
export YDM_YOLO_NMS_TH=0.45
export YDM_YOLO_MASK_TH=0.5

# FlowNet 配置
export YDM_FLOW_NET_MODEL_PATH="$SCRIPT_DIR/FastFlowNet/export/fastflownet_things3d_dynamic.onnx"
export YDM_FLOW_NET_KIND=FASTFLOWNET

# ✅ ROS 实时发布（直接发布，不需要 PCD 磁盘保存）
export YDM_ROS=1
export YDM_PCD_DUMP_DYNAMIC=0      # 关闭 PCD 磁盘保存（实时发布已涵盖）

# ✅ 动态概率可视化（关键点着色）
export YDM_DRAW_DYNPROB=${YDM_DRAW_DYNPROB:-1}

# ✅ 启用MapPoint动态概率传播（LBA权重依赖此项）
export YDM_DYN_UPDATE_MP=1

# ✅ 动态剔除模式：hard / soft（默认 soft）
export YDM_DYN_CULL_MODE=${YDM_DYN_CULL_MODE:-soft}
export YDM_DYNPROB_TAU_DROP=${YDM_DYNPROB_TAU_DROP:-0.60} # 剔除阈值（walking_xyz需要更激进）
export YDM_DYNPROB_W_SOFT_TH=${YDM_DYNPROB_W_SOFT_TH:-0.40} # 软权重阈值（p_dyn>0.4就开始降权）

# ✅ 实验调参
export YDM_DYNPROB_RHO=${YDM_DYNPROB_RHO:-0.95}              # 先验权重（stride>1时需要高值保持记忆）
export YDM_DYNPROB_WARP_DECAY=${YDM_DYNPROB_WARP_DECAY:-0.95} # warp概率衰减（0.95: stride=3时2帧后p=0.86仍有效）
export YDM_DYNPROB_LAMBDA_W=${YDM_DYNPROB_LAMBDA_W:-8.0}     # 权重正则化（抑制单通道独大）
export YDM_DYNPROB_W_RES_MAX=${YDM_DYNPROB_W_RES_MAX:-0.35}  # 残差权重上限
export YDM_DYNPROB_SR_MIN=${YDM_DYNPROB_SR_MIN:-0.75}        # sigmoid缩放下限（减缓饱和）
export YDM_DYNPROB_SR_RATIO=${YDM_DYNPROB_SR_RATIO:-0.60}    # sigmoid缩放比例
export YDM_DYNPROB_TAU_EPI=${YDM_DYNPROB_TAU_EPI:-1.0}       # 极线距离阈值（收紧，让极线通道有效）
export YDM_DYNPROB_SIGMA_EPI=${YDM_DYNPROB_SIGMA_EPI:-1.5}   # 极线高斯sigma（d=2px → p_epi≈0.59，有区分度）
export YDM_DYNPROB_F_INLIER_MIN=${YDM_DYNPROB_F_INLIER_MIN:-30}
export YDM_DYNPROB_F_MAX_SAMPLES=${YDM_DYNPROB_F_MAX_SAMPLES:-2000}

# ✅ 光流去噪
export YDM_FLOW_DENOISE=${YDM_FLOW_DENOISE:-1}       # 中值滤波去噪
export YDM_FLOW_DENOISE_KSIZE=${YDM_FLOW_DENOISE_KSIZE:-5} # 滤波核大小
export YDM_FLOW_MIN_MAG=${YDM_FLOW_MIN_MAG:-0.3}     # 光流最小幅值（低于此值归零）
export YDM_RESIDUAL_MAX_CLAMP=${YDM_RESIDUAL_MAX_CLAMP:-20.0} # 残差上限截断

# ✅ 动态概率日志（用于确认是否计算）
export YDM_DYNPROB_LOG=${YDM_DYNPROB_LOG:-1}
export YDM_DYNPROB_MASK_STATS=${YDM_DYNPROB_MASK_STATS:-1}
export YDM_DYNPROB_LOG_PATH=${YDM_DYNPROB_LOG_PATH:-/tmp/ydm_dynprob.log}

# ✅ ROS 坐标系转换模式（解决点云/Octomap/Costmap的z方向问题）
# 可用模式:
#   IDENTITY       - 不转换（调试用，ORB坐标系直接输出）
#   FLIP_Z         - 仅翻转Z轴（如果地面/天花板颠倒）
#   NO_FLIP_Y      - 不翻转Y轴（调试用）
#   CAMERA_OPTICAL - 标准OpenCV→ROS转换（默认）
# 默认: CAMERA_OPTICAL (x_ros=z_orb, y_ros=-x_orb, z_ros=-y_orb)
# 如果RViz中点云z方向不对，尝试: FLIP_Z 或 NO_FLIP_Y
export YDM_ROS_TRANSFORM_MODE=${YDM_ROS_TRANSFORM_MODE:-CAMERA_OPTICAL}

# 调试可视化
export YDM_VIEW_DEBUG=0
export YDM_VIEW_DEBUG_EVERY=1        # 每1帧刷新一次
export YDM_VIEW_RESIDUAL_MAX=50      # Residual 归一化上限（像素）
export YDM_VIEW_FLOW_MAX=15          # Flow 归一化上限（像素）

# ✅ YDM Debug 图像保存（可选）
export YDM_VIEW_DEBUG_SAVE=0         # 0=不保存（默认），1=保存到本地
export YDM_VIEW_DEBUG_SAVE_PATH="$SCRIPT_DIR/ydm_debug"  # 保存路径
export YDM_VIEW_DEBUG_SAVE_EVERY=3  # 每N帧保存一次（避免过多文件）

# ✅ 新增：残差计算参数（这些是关键！）
export YDM_RESIDUAL_ITERATIONS=5   # 迭代次数（默认7，可调 1-20）

# ✅ 新增：残差调度与复用
# 如果边缘泄露严重，可临时禁用复用验证影响
export YDM_RESIDUAL_REUSE=1
export YDM_RESIDUAL_WARP_REUSE=1
export YDM_RESIDUAL_MAX_REUSE=0  # 从2降到1，减少旧数据影响
export YDM_VERIFY_USE_REUSED_MOTION=1
export YDM_DEBUG_SCHED=1

# ✅ 调试开关：需要时可手动跳过（默认开启优化）
export YDM_SKIP_POSE_OPT=${YDM_SKIP_POSE_OPT:-0}
export YDM_SKIP_LBA=${YDM_SKIP_LBA:-0}

# 抑制裂纹/闪烁：丢掉深度边缘像素 + 腐蚀有效深度区域
export YDM_DEPTH_EDGE_TH=0.15
export YDM_VALID_ERODE=2

# 弱纹理区域过滤：提高梯度阈值抑制白墙噪声
export YDM_BG_GRAD_TH=10

# ✅ 新增：动态物体检测参数
export YDM_OVERLAP_DYNAMIC_TH=0.7   # YOLO 实例重叠阈值（范围 0.0-1.0）
                                      # - 计算公式: ratio = overlap / min(instance_size, motion_size)
                                      # - ratio > 0.70 → 标记为动态
                                      # - 0.5 = 宽松（更多动态物体）
                                      # - 0.9 = 严格（仅高度重叠的）
                                      # - 推荐: 0.60-0.80

export YDM_REFINE_DILATE=7          # 动态掩码膨胀核大小（像素）
                                      # - 扩展动态区域边界，确保完全覆盖
                                      # - 0 = 不膨胀（可能有遗漏边缘）
                                      # - 3 = 默认（平衡覆盖和精度）
                                      # - 5 = 激进（确保覆盖但可能过度）
                                      # - 7 = 快速运动场景（覆盖边缘泄露）
                                      # - 推荐: 1-7

# ✅ 新增：调试输出
export YDM_DEBUG_DYNAMIC=0           # 启用详细日志
export YDM_VERBOSE=1                 # 启用通用调试信息
export YDM_REF_DEBUG=1               # 打印时序稳定与动量调试

# ✅ Option B: 背景迭代剥离 + GN 位姿精修（✅ 现已启用 - 所有关键 bug 已修复！）
export YDM_BG_PEEL=1                       # 启用背景剥离模式（0=关闭，1=开启）
export YDM_BG_PEEL_ITERS=5                 # 迭代次数（DIO-SLAM 论文推荐值）
export YDM_BG_PEEL_STRIDE=4                # GN/统计采样步长（越大越快但thr更抖）
export YDM_BG_PEEL_SIGMA_SCALE=8        # thr = median + sigma*1.4826*MAD（6→8，放宽背景剥离）
export YDM_BG_PEEL_MIN_PX=3.0              # thr 最小值（防止某些帧thr过小导致背景乱闪）
export YDM_BG_PEEL_HUBER_DELTA=5.0         # Huber鲁棒核（若你用于位姿/权重）
export YDM_BG_PEEL_MIN_INLIER_RATIO=0.5    # early stop 背景占比下限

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
export YDM_FLOW_CONSISTENCY=0
export YDM_FLOW_CONSISTENCY_MODE=KEEP
export YDM_FLOW_CONSISTENCY_TH=3.0

# ✅ 新增：性能计时系统（每N帧统计一次平均用时）
export YDM_PERF_TIMING=${YDM_PERF_TIMING:-1}           # 启用详细计时统计
export YDM_PERF_TIMING_WINDOW=${YDM_PERF_TIMING_WINDOW:-10}  # 每10帧输出一次统计

# ✅ 新增：FlowNet异步执行（与ORB提取并行）
export YDM_FLOWNET_ASYNC=${YDM_FLOWNET_ASYNC:-1}      # 0=同步（默认），1=异步

# ✅ 新增：综合诊断日志（CSV格式，用于离线分析）
export YDM_DIAG_LOG=${YDM_DIAG_LOG:-1}
export YDM_DIAG_LOG_PATH=${YDM_DIAG_LOG_PATH:-/home/max/DynamicSLAM/YOLOv8-ORBSLAM/Data_Record/ydm_diag.csv}

# 禁用旧的pipeline profiling（避免重复输出）
export YDM_PIPELINE_PROFILE=${YDM_PIPELINE_PROFILE:-0}
export YDM_PIPELINE_PROFILE_EVERY=30

echo ""
echo "========================================="
echo "YDM Dynamic SLAM Configuration"
echo "========================================="
echo "ROS Publishing: $YDM_ROS"
echo "Transform Mode: $YDM_ROS_TRANSFORM_MODE"
echo "BG Peeling: $YDM_BG_PEEL (iterations=$YDM_BG_PEEL_ITERS)"
echo "Temporal Smooth: $YDM_REF_TEMPORAL"
echo "Performance Timing: $YDM_PERF_TIMING (window=$YDM_PERF_TIMING_WINDOW)"
echo "FlowNet Async: $YDM_FLOWNET_ASYNC"
echo "Diagnostic Log: $YDM_DIAG_LOG (path=$YDM_DIAG_LOG_PATH)"
echo "========================================="
echo ""

./Examples/RGB-D/rgbd_tum \
    Vocabulary/ORBvoc.txt \
    Examples/RGB-D/TUM3.yaml \
    /home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz \
    /home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz/freiburg3_walking_xyz.txt \
    "${1-}"
