#!/usr/bin/env bash
# YDM-SLAM 环境变量配置文件
# 用途: 集中管理 SLAM、动态概率、光流等底层算法参数
# 使用: source config/ydm_env.sh

# ========================================
# 模型路径配置
# ========================================
export YDM_YOLO_MODEL_PATH="${YDM_YOLO_MODEL_PATH:-${SCRIPT_DIR:-$(pwd)}/models/yolo11s-seg.onnx}"
export YDM_FLOW_NET_MODEL_PATH="${YDM_FLOW_NET_MODEL_PATH:-${SCRIPT_DIR:-$(pwd)}/FastFlowNet/export/fastflownet_things3d_dynamic.onnx}"
export YDM_FLOW_NET_KIND="${YDM_FLOW_NET_KIND:-FASTFLOWNET}"
export YDM_DISABLE_FLOWNET="${YDM_DISABLE_FLOWNET:-0}"

# ========================================
# 观测调度策略
# ========================================
# 低频观测步长 (每 N 帧执行一次 YOLO + FlowNet)
export YDM_OBS_STRIDE="${YDM_OBS_STRIDE:-5}"
# 预热帧数 (前 N 帧不执行动态检测)
export YDM_OBS_WARMUP_FRAMES="${YDM_OBS_WARMUP_FRAMES:-0}"
# 强制仅在指定帧执行 YOLO (0=正常模式)
export YDM_FORCE_YOLO_ONLY_FRAMES="${YDM_FORCE_YOLO_ONLY_FRAMES:-0}"

# ========================================
# YOLO 检测参数
# ========================================
export YDM_YOLO_CONF_TH="${YDM_YOLO_CONF_TH:-0.5}"
export YDM_YOLO_NMS_TH="${YDM_YOLO_NMS_TH:-0.45}"
export YDM_YOLO_MASK_TH="${YDM_YOLO_MASK_TH:-0.5}"

# ========================================
# 动态概率参数
# ========================================
# 动态物体剔除阈值 (概率 > 此值则从地图中删除)
export YDM_DYNPROB_TAU_DROP="${YDM_DYNPROB_TAU_DROP:-0.75}"
# 动态物体检测重叠度阈值
export YDM_OVERLAP_DYNAMIC_TH="${YDM_OVERLAP_DYNAMIC_TH:-0.2}"
# 精修膨胀半径 (像素)
export YDM_REFINE_DILATE="${YDM_REFINE_DILATE:-7}"

# 动态概率可视化与日志
export YDM_DRAW_DYNPROB="${YDM_DRAW_DYNPROB:-1}"
export YDM_DYN_CULL_MODE="${YDM_DYN_CULL_MODE:-soft}"
export YDM_DYNPROB_LOG="${YDM_DYNPROB_LOG:-0}"
export YDM_DYNPROB_MASK_STATS="${YDM_DYNPROB_MASK_STATS:-0}"
export YDM_DYNPROB_LOG_PATH="${YDM_DYNPROB_LOG_PATH:-/tmp/ydm_dynprob.log}"

# ========================================
# ROS 发布配置
# ========================================
export YDM_ROS="${YDM_ROS:-1}"
export YDM_ROS_PUBLISH_TF="${YDM_ROS_PUBLISH_TF:-0}"  # Gazebo 已发布 TF，这里关闭
export YDM_ROS_CAMERA_FRAME="${YDM_ROS_CAMERA_FRAME:-rgbd_camera_color_optical_frame}"
export YDM_ROS_TRANSFORM_MODE="${YDM_ROS_TRANSFORM_MODE:-CAMERA_OPTICAL}"
export YDM_ROS_TF_RATE_HZ="${YDM_ROS_TF_RATE_HZ:-10}"
export YDM_ROS_MAP_RATE_HZ="${YDM_ROS_MAP_RATE_HZ:-10}"

# ========================================
# 点云地图配置
# ========================================
export YDM_PCD_DUMP_DYNAMIC="${YDM_PCD_DUMP_DYNAMIC:-0}"
export YDM_PCD_GLOBAL="${YDM_PCD_GLOBAL:-1}"
export YDM_PCD_REBUILD_ON_MAP_UPDATE="${YDM_PCD_REBUILD_ON_MAP_UPDATE:-1}"
export YDM_PCD_REBUILD_STRIDE="${YDM_PCD_REBUILD_STRIDE:-1}"
export YDM_PCD_REBUILD_ON_KF="${YDM_PCD_REBUILD_ON_KF:-1}"        # 强制 KF 重建
export YDM_PCD_REBUILD_KF_STRIDE="${YDM_PCD_REBUILD_KF_STRIDE:-1}"  # 每帧都尝试

# 深度范围过滤 (匹配 RealSense D435i 规格)
export YDM_PCD_MIN_DEPTH="${YDM_PCD_MIN_DEPTH:-0.05}"
export YDM_PCD_MAX_DEPTH="${YDM_PCD_MAX_DEPTH:-4.8}"
export YDM_FREE_CLOUD_RANGE="${YDM_FREE_CLOUD_RANGE:-3.0}"

# 点云下采样步长 (值越大越稀疏，性能越好)
export YDM_PCD_PIXEL_STRIDE="${YDM_PCD_PIXEL_STRIDE:-4}"  # 从默认2改为4，减少点云密度

# ========================================
# 残差与光流计算
# ========================================
export YDM_RESIDUAL_ITERATIONS="${YDM_RESIDUAL_ITERATIONS:-5}"

# 残差复用策略 (加速计算)
export YDM_RESIDUAL_REUSE="${YDM_RESIDUAL_REUSE:-0}"
export YDM_RESIDUAL_WARP_REUSE="${YDM_RESIDUAL_WARP_REUSE:-0}"
export YDM_RESIDUAL_MAX_REUSE="${YDM_RESIDUAL_MAX_REUSE:-1}"
export YDM_VERIFY_USE_REUSED_MOTION="${YDM_VERIFY_USE_REUSED_MOTION:-1}"

# FlowNet 异步执行
export YDM_FLOWNET_ASYNC="${YDM_FLOWNET_ASYNC:-0}"
# 强制使用前一帧 (会导致每帧都跑 FlowNet，谨慎开启)
export YDM_FLOW_FORCE_PREV="${YDM_FLOW_FORCE_PREV:-0}"

# 光流时间平滑
export YDM_FLOW_SMOOTH="${YDM_FLOW_SMOOTH:-1}"

# 光流一致性检查
export YDM_FLOW_CONSISTENCY="${YDM_FLOW_CONSISTENCY:-0}"
export YDM_FLOW_CONSISTENCY_MODE="${YDM_FLOW_CONSISTENCY_MODE:-KEEP}"
export YDM_FLOW_CONSISTENCY_TH="${YDM_FLOW_CONSISTENCY_TH:-3.0}"

# ========================================
# 背景剥离 (Background Peeling)
# ========================================
export YDM_BG_PEEL="${YDM_BG_PEEL:-1}"
export YDM_BG_PEEL_ITERS="${YDM_BG_PEEL_ITERS:-5}"
export YDM_BG_PEEL_STRIDE="${YDM_BG_PEEL_STRIDE:-4}"
export YDM_BG_PEEL_SIGMA_SCALE="${YDM_BG_PEEL_SIGMA_SCALE:-6}"
export YDM_BG_PEEL_MIN_PX="${YDM_BG_PEEL_MIN_PX:-3.0}"
export YDM_BG_PEEL_HUBER_DELTA="${YDM_BG_PEEL_HUBER_DELTA:-5.0}"
export YDM_BG_PEEL_MIN_INLIER_RATIO="${YDM_BG_PEEL_MIN_INLIER_RATIO:-0.3}"

# ========================================
# 时序稳定性 (Temporal Stability)
# ========================================
export YDM_REF_TEMPORAL="${YDM_REF_TEMPORAL:-1}"
export YDM_REF_ALPHA_ON="${YDM_REF_ALPHA_ON:-0.40}"
export YDM_REF_ALPHA_OFF="${YDM_REF_ALPHA_OFF:-0.08}"
export YDM_REF_P_ON="${YDM_REF_P_ON:-0.60}"
export YDM_REF_P_OFF="${YDM_REF_P_OFF:-0.40}"
export YDM_REF_TTL="${YDM_REF_TTL:-2}"
export YDM_REF_VOTE3="${YDM_REF_VOTE3:-1}"

# ========================================
# 深度边缘抑制 (防止裂纹/闪烁)
# ========================================
export YDM_DEPTH_EDGE_TH="${YDM_DEPTH_EDGE_TH:-0.15}"
export YDM_VALID_ERODE="${YDM_VALID_ERODE:-2}"
export YDM_BG_GRAD_TH="${YDM_BG_GRAD_TH:-10}"

# ========================================
# 调试与性能
# ========================================
export YDM_VERIFY_DEBUG_ONLY="${YDM_VERIFY_DEBUG_ONLY:-0}"
export YDM_DEBUG_DYNAMIC="${YDM_DEBUG_DYNAMIC:-0}"
export YDM_VERBOSE="${YDM_VERBOSE:-0}"
export YDM_REF_DEBUG="${YDM_REF_DEBUG:-0}"
export YDM_DEBUG_SCHED="${YDM_DEBUG_SCHED:-0}"

# 可视化调试
export YDM_VIEW_DEBUG="${YDM_VIEW_DEBUG:-0}"
export YDM_VIEW_DEBUG_EVERY="${YDM_VIEW_DEBUG_EVERY:-1}"
export YDM_VIEW_RESIDUAL_MAX="${YDM_VIEW_RESIDUAL_MAX:-50}"
export YDM_VIEW_FLOW_MAX="${YDM_VIEW_FLOW_MAX:-15}"

# 性能计时系统
export YDM_PERF_TIMING="${YDM_PERF_TIMING:-0}"
export YDM_PERF_TIMING_WINDOW="${YDM_PERF_TIMING_WINDOW:-10}"

# 旧的 Pipeline Profiling (已弃用)
export YDM_PIPELINE_PROFILE="${YDM_PIPELINE_PROFILE:-0}"
export YDM_PIPELINE_PROFILE_EVERY="${YDM_PIPELINE_PROFILE_EVERY:-30}"

echo "[ydm_env.sh] YDM-SLAM 环境变量已加载"
echo "  YOLO Model: $YDM_YOLO_MODEL_PATH"
echo "  FlowNet Model: $YDM_FLOW_NET_MODEL_PATH"
echo "  OBS Stride: $YDM_OBS_STRIDE"
echo "  Dynamic Prob Threshold: $YDM_DYNPROB_TAU_DROP"
echo "  BG Peeling: $YDM_BG_PEEL"
echo "  Performance Timing: $YDM_PERF_TIMING"
