#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

ROS_SETUP="/opt/ros/${ROS_DISTRO:-noetic}/setup.bash"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS setup not found at $ROS_SETUP" >&2
  exit 1
fi

source "$ROS_SETUP"

cleanup() {
    if [[ -n "${TELEOP_PID:-}" ]]; then
        kill "$TELEOP_PID" 2>/dev/null || true
    fi
    if [[ -n "${SLAM_PID:-}" ]]; then
        kill "$SLAM_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT

# 如果有catkin workspace，也source它
if [[ -f "$SCRIPT_DIR/ros_ws/devel/setup.bash" ]]; then
  source "$SCRIPT_DIR/ros_ws/devel/setup.bash"
fi

# ========================================
# 配置参数
# ========================================
VOCAB_PATH="${VOCAB_PATH:-$SCRIPT_DIR/Vocabulary/ORBvoc.txt}"
SETTINGS_PATH="${SETTINGS_PATH:-$SCRIPT_DIR/Examples/RGB-D/RealSense_D435i.yaml}"

# Gazebo TurtleBot RGB-D 相机话题
# ⚠️ 重要：确认这些话题与你的 Gazebo 世界文件中的 RealSense 插件配置匹配
RGB_TOPIC="${RGB_TOPIC:-/realsense_gazebo_plugin/camera/color/image_raw}"
DEPTH_TOPIC="${DEPTH_TOPIC:-/realsense_gazebo_plugin/camera/depth/image_raw}"
QUEUE_SIZE="${QUEUE_SIZE:-10}"

# 机器人速度控制话题（不同 TurtleBot / Gazebo 模型可能不同）
CMD_VEL_TOPIC="${CMD_VEL_TOPIC:-/cmd_vel}"

# ========================================
# YDM-SLAM 动态概率配置
# ========================================
export YDM_YOLO_MODEL_PATH="$SCRIPT_DIR/models/yolo11s-seg.onnx"
export YDM_FORCE_YOLO_ONLY_FRAMES=0

# 低频观测（统一步长）
# 说明：Tracking.cc 里 residual/FlowNet 调度使用 YdmObsStride()，因此该值也会影响 FastFlowNet 执行频率。
export YDM_OBS_STRIDE=${YDM_OBS_STRIDE:-5}
# 若你希望“从第一帧开始就每 N 帧跑一次”，把 warmup 设为 0
export YDM_OBS_WARMUP_FRAMES=${YDM_OBS_WARMUP_FRAMES:-0}
export YDM_VERIFY_DEBUG_ONLY=0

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
export YDM_PCD_GLOBAL=${YDM_PCD_GLOBAL:-1}
export YDM_PCD_REBUILD_ON_MAP_UPDATE=1
export YDM_PCD_REBUILD_STRIDE=${YDM_PCD_REBUILD_STRIDE:-1}
export YDM_PCD_REBUILD_ON_KF=${YDM_PCD_REBUILD_ON_KF:-0}
export YDM_PCD_REBUILD_KF_STRIDE=${YDM_PCD_REBUILD_KF_STRIDE:-0}
export YDM_ROS_MAP_RATE_HZ=${YDM_ROS_MAP_RATE_HZ:-10}

# 深度范围过滤 (匹配相机规格: 0.1m - 5.0m)
export YDM_PCD_MIN_DEPTH=${YDM_PCD_MIN_DEPTH:-0.05}
export YDM_PCD_MAX_DEPTH=${YDM_PCD_MAX_DEPTH:-4.8}
export YDM_FREE_CLOUD_RANGE=4.8

# TF/Pose Keepalive 配置：当机器人静止时持续发布 TF 和 pose
export YDM_ROS_TF_RATE_HZ=${YDM_ROS_TF_RATE_HZ:-10}  # 10Hz 发布频率

# Gazebo/URDF 已经发布了相机的 TF（base_link -> realsense_*_optical_frame）。
# 为了让 TF 树保持单父节点，YDM-SLAM 不再发布 TF，仅发布 /ydm/camera_pose；
# map->odom 由 ROS 侧桥接节点根据 /ydm/camera_pose + (odom->camera) 计算得到。
export YDM_ROS_PUBLISH_TF=${YDM_ROS_PUBLISH_TF:-0}
export YDM_ROS_CAMERA_FRAME=${YDM_ROS_CAMERA_FRAME:-rgbd_camera_color_optical_frame}

# 动态概率可视化
export YDM_DRAW_DYNPROB=${YDM_DRAW_DYNPROB:-1}
export YDM_DYN_CULL_MODE=${YDM_DYN_CULL_MODE:-soft}
export YDM_DYNPROB_TAU_DROP=0.55

# 动态概率日志
export YDM_DYNPROB_LOG=${YDM_DYNPROB_LOG:-0}
export YDM_DYNPROB_MASK_STATS=${YDM_DYNPROB_MASK_STATS:-0}
export YDM_DYNPROB_LOG_PATH=${YDM_DYNPROB_LOG_PATH:-/tmp/ydm_dynprob.log}

# ROS 坐标系转换模式
export YDM_ROS_TRANSFORM_MODE=${YDM_ROS_TRANSFORM_MODE:-CAMERA_OPTICAL}

# 调试可视化
export YDM_VIEW_DEBUG=0
export YDM_VIEW_DEBUG_EVERY=1
export YDM_VIEW_RESIDUAL_MAX=50
export YDM_VIEW_FLOW_MAX=15

# 残差计算参数
export YDM_RESIDUAL_ITERATIONS=5

# 残差调度与复用
export YDM_RESIDUAL_REUSE=1
export YDM_RESIDUAL_WARP_REUSE=1
export YDM_RESIDUAL_MAX_REUSE=1
export YDM_VERIFY_USE_REUSED_MOTION=1
export YDM_DEBUG_SCHED=0

# 抑制裂纹/闪烁
export YDM_DEPTH_EDGE_TH=0.15
export YDM_VALID_ERODE=2
export YDM_BG_GRAD_TH=10

# 动态物体检测参数
export YDM_OVERLAP_DYNAMIC_TH=0.2
export YDM_REFINE_DILATE=7

# 调试输出
export YDM_DEBUG_DYNAMIC=0
export YDM_VERBOSE=0
export YDM_REF_DEBUG=0

# 背景迭代剥离
export YDM_BG_PEEL=1
export YDM_BG_PEEL_ITERS=5
export YDM_BG_PEEL_STRIDE=4
export YDM_BG_PEEL_SIGMA_SCALE=6
export YDM_BG_PEEL_MIN_PX=3.0
export YDM_BG_PEEL_HUBER_DELTA=5.0
export YDM_BG_PEEL_MIN_INLIER_RATIO=0.3

# 光流时间平滑
export YDM_FLOW_SMOOTH=1

# 时序稳定
export YDM_REF_TEMPORAL=1
export YDM_REF_ALPHA_ON=0.40
export YDM_REF_ALPHA_OFF=0.08
export YDM_REF_P_ON=0.60
export YDM_REF_P_OFF=0.40
export YDM_REF_TTL=2
export YDM_REF_VOTE3=1

# Flow consistency
export YDM_FLOW_CONSISTENCY=0
export YDM_FLOW_CONSISTENCY_MODE=KEEP
export YDM_FLOW_CONSISTENCY_TH=3.0

# 性能计时系统
export YDM_PERF_TIMING=${YDM_PERF_TIMING:-0}
export YDM_PERF_TIMING_WINDOW=${YDM_PERF_TIMING_WINDOW:-10}

# FlowNet 异步执行
export YDM_FLOWNET_ASYNC=${YDM_FLOWNET_ASYNC:-1}
# 重要：YDM_FLOW_FORCE_PREV=1 会在 Tracking.cc 中强制 residual_stride=1（等价于每帧都跑 FastFlowNet）。
# 要实现“每 5 帧执行一次”，请保持为 0。
export YDM_FLOW_FORCE_PREV=${YDM_FLOW_FORCE_PREV:-0}
export YDM_RESIDUAL_REUSE=${YDM_RESIDUAL_REUSE:-0}
export YDM_RESIDUAL_WARP_REUSE=${YDM_RESIDUAL_WARP_REUSE:-0}

# 禁用旧的pipeline profiling
export YDM_PIPELINE_PROFILE=${YDM_PIPELINE_PROFILE:-0}
export YDM_PIPELINE_PROFILE_EVERY=30

echo ""
echo "========================================="
echo "YDM-SLAM Gazebo TurtleBot Configuration"
echo "========================================="
echo "RGB Topic:   $RGB_TOPIC"
echo "Depth Topic: $DEPTH_TOPIC"
echo "ROS Publishing: $YDM_ROS"
echo "Transform Mode: $YDM_ROS_TRANSFORM_MODE"
echo "BG Peeling: $YDM_BG_PEEL (iterations=$YDM_BG_PEEL_ITERS)"
echo "Temporal Smooth: $YDM_REF_TEMPORAL"
echo "Performance Timing: $YDM_PERF_TIMING (window=$YDM_PERF_TIMING_WINDOW)"
echo "FlowNet Async: $YDM_FLOWNET_ASYNC"
echo "========================================="
echo ""

# 检查Gazebo是否在运行
if ! rostopic list 2>/dev/null | grep -q "$RGB_TOPIC"; then
    echo "⚠️  警告: 未检测到 $RGB_TOPIC 话题"
    echo "请确认Gazebo和TurtleBot已启动"
    echo ""
fi

# ========================================
# 模块启动控制
# ========================================
ENABLE_SLAM="${ENABLE_SLAM:-1}"
ENABLE_TF_BRIDGE="${ENABLE_TF_BRIDGE:-1}"
ENABLE_OCTOMAP="${ENABLE_OCTOMAP:-1}"
ENABLE_COSTMAP_BUILDER="${ENABLE_COSTMAP_BUILDER:-1}"
ENABLE_NAVIGATION="${ENABLE_NAVIGATION:-1}"
ENABLE_EXPLORATION="${ENABLE_EXPLORATION:-1}"  # 默认开启自主探索
ENABLE_RVIZ="${ENABLE_RVIZ:-1}"

# 启动选项
ENABLE_KEYBOARD="${ENABLE_KEYBOARD:-1}"
FRAME_ID="${FRAME_ID:-map}"
ODOM_FRAME="${ODOM_FRAME:-odom}"
USE_YDM_INFLATED="${USE_YDM_INFLATED:-1}"  # 1=使用YDM costmap (推荐)
USE_TEB="${USE_TEB:-1}"
USE_YDM_GLOBAL_PLANNER="${USE_YDM_GLOBAL_PLANNER:-1}"
EXPLORER_PLANNER_TYPE="${EXPLORER_PLANNER_TYPE:-thetastar}"
USE_MOVE_BASE_FLEX="${USE_MOVE_BASE_FLEX:-1}"  # 默认使用 move_base_flex

# 机器人碰撞半径（影响障碍物膨胀）
ROBOT_RADIUS="${ROBOT_RADIUS:-0.40}"

# 将 1/0 转换为 roslaunch 需要的 true/false
_bool() { [ "$1" = "1" ] && echo "true" || echo "false"; }
USE_YDM_INFLATED_BOOL=$(_bool "$USE_YDM_INFLATED")
USE_TEB_BOOL=$(_bool "$USE_TEB")
USE_YDM_GLOBAL_PLANNER_BOOL=$(_bool "$USE_YDM_GLOBAL_PLANNER")
USE_MOVE_BASE_FLEX_BOOL=$(_bool "$USE_MOVE_BASE_FLEX")

# ========================================
# ThetaStar 规划器参数 (统一配置)
# ========================================
# 未知空间约束 (探索任务需要宽松设置)
THETASTAR_UNKNOWN_RATIO_MAX="${THETASTAR_UNKNOWN_RATIO_MAX:-0.80}"    # 路径中最大未知比例
THETASTAR_MAX_UNK_RUN="${THETASTAR_MAX_UNK_RUN:-5.0}"                 # 连续未知区域最大长度(m)
THETASTAR_UNKNOWN_TOTAL_MAX="${THETASTAR_UNKNOWN_TOTAL_MAX:-20.0}"   # 路径总未知长度最大(m), 0=不限制

# 代价阈值
THETASTAR_FREE_TH="${THETASTAR_FREE_TH:-40}"                         # 自由空间阈值
THETASTAR_LETHAL_TH="${THETASTAR_LETHAL_TH:-50}"                     # 致命障碍物阈值 (指数衰减后应降低)

# 动态惩罚
THETASTAR_LAMBDA_DYN="${THETASTAR_LAMBDA_DYN:-20.0}"                 # 动态惩罚系数 (降低以避免过度规避)

echo "启动配置:"
echo "  [1] YDM-SLAM: $([ "$ENABLE_SLAM" = "1" ] && echo "✅" || echo "❌")"
echo "  [2] TF 桥接: $([ "$ENABLE_TF_BRIDGE" = "1" ] && echo "✅" || echo "❌")"
echo "  [3] OctoMap: $([ "$ENABLE_OCTOMAP" = "1" ] && echo "✅" || echo "❌")"
echo "  [4] Costmap 构建: $([ "$ENABLE_COSTMAP_BUILDER" = "1" ] && echo "✅" || echo "❌")"
echo "  [5] 导航栈: $([ "$ENABLE_NAVIGATION" = "1" ] && echo "✅" || echo "❌")"
echo "  [6] 探索规划: $([ "$ENABLE_EXPLORATION" = "1" ] && echo "✅" || echo "❌")"
echo "  [7] RViz: $([ "$ENABLE_RVIZ" = "1" ] && echo "✅" || echo "❌")"
echo ""
echo "提示: 设置环境变量可以控制启动项:"
echo "  ENABLE_OCTOMAP=0 ./run_gazebo_turtlebot.sh      # 禁用OctoMap"
echo "  ENABLE_NAVIGATION=0 ./run_gazebo_turtlebot.sh   # 禁用导航"
echo "  ENABLE_EXPLORATION=0 ./run_gazebo_turtlebot.sh  # 禁用自主探索（手动控制）"
echo "  ENABLE_RVIZ=0 ./run_gazebo_turtlebot.sh         # 禁用RViz（后台运行）"
echo ""
echo "快捷脚本:"
echo "  ./run_slam_mapping.sh       # 仅建图（无导航）"
echo "  ./run_manual_navigation.sh  # 手动导航（无自主探索）"
echo "  ./run_gazebo_turtlebot.sh   # 完整系统（含自主探索）"
echo ""

# ========================================
# 启动各个节点
# ========================================

# # 1. 后台启动 Keyboard Teleop（如果启用）
# if [ "$ENABLE_KEYBOARD" = "1" ]; then
#     echo "启动键盘控制节点 (使用 i/j/k/l/u/o/m/,/. 控制)..."
#     # 在新终端中启动键盘控制
#     if command -v gnome-terminal &> /dev/null; then
#         gnome-terminal -- bash -c "source $ROS_SETUP; rosrun turtlebot3_teleop turtlebot3_teleop_key || rosrun teleop_twist_keyboard teleop_twist_keyboard.py" &
#     elif command -v xterm &> /dev/null; then
#         xterm -e "bash -c 'source $ROS_SETUP; rosrun turtlebot3_teleop turtlebot3_teleop_key || rosrun teleop_twist_keyboard teleop_twist_keyboard.py'" &
#     else
#         echo "⚠️  未找到 gnome-terminal 或 xterm，跳过键盘控制"
#         echo "   可手动运行: rosrun turtlebot3_teleop turtlebot3_teleop_key"
#     fi
#     TELEOP_PID=$!
#     sleep 1
# else
#     TELEOP_PID=""
# fi

# 2. 后台启动 ORB-SLAM3
echo "启动 YDM-SLAM (后台运行)..."
$SCRIPT_DIR/Examples/ROS/rgbd_ros "$VOCAB_PATH" "$SETTINGS_PATH" \
  _rgb_topic:="$RGB_TOPIC" \
  _depth_topic:="$DEPTH_TOPIC" \
  _queue_size:="$QUEUE_SIZE" &

SLAM_PID=$!
echo "✅ YDM-SLAM 已启动 (PID: $SLAM_PID)"

# 等待SLAM初始化并发布话题
echo "等待 YDM-SLAM 初始化..."
sleep 1

# 检查SLAM进程是否还在运行
if ! kill -0 $SLAM_PID 2>/dev/null; then
    echo "❌ YDM-SLAM 启动失败，请检查错误信息"
    exit 1
fi

echo "✅ YDM-SLAM 进程运行正常"
sleep 1

# 等待 YDM-SLAM 开始发布 TF 和话题
echo "等待 YDM-SLAM 发布 TF 和点云话题..."
MAX_WAIT=4
WAITED=0
while [ $WAITED -lt $MAX_WAIT ]; do
    # 检查是否有 TF 发布
    if timeout 1 rostopic echo -n 1 /tf &>/dev/null; then
        echo "  ✅ TF 发布检测到"
        # 进一步检查关键话题：camera_pose + 点云（用于 map->odom bridge 以及 costmap）
        if timeout 1 rostopic echo -n 1 /ydm/camera_pose &>/dev/null; then
            echo "  ✅ camera_pose 话题发布检测到"
            if timeout 1 rostopic echo -n 1 /ydm/static_cloud_cam &>/dev/null; then
                echo "  ✅ 点云话题发布检测到"
                echo "✅ YDM-SLAM 已开始发布数据"
                break
            fi
        fi
    fi
    echo "  等待中... ($WAITED/$MAX_WAIT 秒)"
    sleep 1
    WAITED=$((WAITED + 1))
done

if [ $WAITED -ge $MAX_WAIT ]; then
    echo "⚠️  警告: YDM-SLAM 初始化超时"
    echo "   TF 可能还没有发布，move_base 可能会报错"
    echo "   建议: 在 Gazebo 中移动机器人以触发 SLAM 初始化"
    sleep 2
else
    echo "继续启动导航系统..."
    sleep 1
fi

# 额外检查相机pose话题
echo "检查相机pose话题..."
if timeout 2 rostopic echo -n 1 /ydm/camera_pose &>/dev/null; then
    echo "  ✅ camera_pose 话题正常"
else
    echo "  ⚠️ camera_pose 话题未发布，需要机器人移动来初始化SLAM"
fi
sleep 1

# 先做预热旋转，让 SLAM 建立初始地图
echo ""
echo "========================================="
echo "🔄 开始 360 度旋转预热 (Warm-up)"
echo "========================================="
echo "等待 5 秒让系统稳定..."
sleep 5

echo "检查速度话题: ${CMD_VEL_TOPIC}"
if rostopic list 2>/dev/null | grep -Fqx "${CMD_VEL_TOPIC}"; then
    # 提示订阅者情况（没有订阅者时机器人通常不会动）
    if timeout 2 rostopic info "${CMD_VEL_TOPIC}" 2>/dev/null | grep -q "Subscribers: None"; then
        echo "⚠️  警告: ${CMD_VEL_TOPIC} 没有订阅者，底盘可能不会响应速度命令"
        echo "   建议先运行: rostopic list | grep cmd_vel"
        echo "   然后设置: CMD_VEL_TOPIC=<实际话题> ./run_gazebo_turtlebot.sh"
    fi
else
    echo "⚠️  警告: 未找到速度话题 ${CMD_VEL_TOPIC}"
    echo "   建议先运行: rostopic list | grep cmd_vel"
    echo "   然后设置: CMD_VEL_TOPIC=<实际话题> ./run_gazebo_turtlebot.sh"
fi

# 0.2 rad/s * 20s = 4 rad ~= 229 degree
rostopic pub -1 "${CMD_VEL_TOPIC}" geometry_msgs/Twist "linear:
  x: 0.0
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.2"

echo "正在旋转..."
sleep 20

# Stop
rostopic pub -1 "${CMD_VEL_TOPIC}" geometry_msgs/Twist "linear:
  x: 0.0
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.0"
echo "✅ 预热完成"
sleep 2

# ========================================
# 3. 模块化启动各个组件
# ========================================

# 存储后台进程 PID
declare -a BG_PIDS=()

# 更新清理函数
cleanup_modules() {
    echo ""
    echo "正在停止所有模块..."
    for pid in "${BG_PIDS[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill "$pid" 2>/dev/null || true
        fi
    done
    if [[ -n "${SLAM_PID:-}" ]]; then
        kill "$SLAM_PID" 2>/dev/null || true
    fi
}
trap cleanup_modules EXIT

echo ""
echo "========================================="
echo "🚀 启动模块化导航系统"
echo "========================================="

# 3.1 TF 桥接（如果启用）
if [ "$ENABLE_TF_BRIDGE" = "1" ]; then
    echo ""
    echo "========================================="
    echo "[1/6] 启动 TF 桥接 (map->odom)"
    echo "========================================="
    roslaunch ydm_octomap_bridge tf_bridge.launch \
        map_frame:="${FRAME_ID}" \
        odom_frame:="${ODOM_FRAME}" \
        camera_frame:="${YDM_ROS_CAMERA_FRAME}" &
    BG_PIDS+=($!)
    echo "✅ TF 桥接已启动 (PID: ${BG_PIDS[-1]})"
    sleep 1
fi

# 3.2 OctoMap（如果启用）
if [ "$ENABLE_OCTOMAP" = "1" ]; then
    echo ""
    echo "========================================="
    echo "[2/6] 启动 OctoMap Server"
    echo "========================================="
    roslaunch ydm_octomap_bridge octomap_from_ydm.launch \
        frame_id:="${FRAME_ID}" \
        resolution:=0.10 \
        cloud_in:=/ydm/static_cloud_cam \
        max_range:=8.0 \
        filter_speckles:=true &
    BG_PIDS+=($!)
    echo "✅ OctoMap 已启动 (PID: ${BG_PIDS[-1]})"
    sleep 1
fi

# 3.3 Costmap 构建器（如果启用）
if [ "$ENABLE_COSTMAP_BUILDER" = "1" ]; then
    echo ""
    echo "========================================="
    echo "[3/6] 启动 2D Costmap 构建器"
    echo "========================================="
    roslaunch ydm_octomap_bridge grid_mapping.launch \
        global_frame:="${FRAME_ID}" \
        odom_frame:="${ODOM_FRAME}" \
        robot_base_frame:=base_footprint \
        robot_radius:="${ROBOT_RADIUS}" \
        max_range:=8.0 &
    BG_PIDS+=($!)
    echo "✅ Costmap 构建器已启动 (PID: ${BG_PIDS[-1]})"
    sleep 1
fi

# 3.4 导航栈（如果启用）
if [ "$ENABLE_NAVIGATION" = "1" ]; then
    echo ""
    echo "========================================="
    echo "[4/6] 启动导航栈 (move_base_flex)"
    echo "========================================="
    echo "配置参数:"
    echo "  全局坐标系: ${FRAME_ID}"
    echo "  里程计坐标系: ${ODOM_FRAME}"
    echo "  使用YDM膨胀图: ${USE_YDM_INFLATED}"
    echo "  使用TEB规划器: ${USE_TEB}"
    echo "  使用YDM Theta*规划器: ${USE_YDM_GLOBAL_PLANNER}"

    roslaunch ydm_move_base_demo move_base_flex_ydm.launch &
    BG_PIDS+=($!)
    # roslaunch ydm_move_base_demo move_base_flex_ydm.launch \
    #     cmd_vel_topic:="${CMD_VEL_TOPIC}" \
    #     global_frame:="${FRAME_ID}" \
    #     local_frame:="${ODOM_FRAME}" \
    #     robot_base_frame:="base_footprint" \
    #     use_ydm_inflated:="${USE_YDM_INFLATED_BOOL}" \
    #     use_teb:="${USE_TEB_BOOL}" \
    #     use_ydm_global_planner:="${USE_YDM_GLOBAL_PLANNER_BOOL}" \
    #     global_costmap_topic:="/ydm/global_costmap_inflated" \
    #     local_costmap_topic:="/ydm/local_costmap_inflated" \
    #     thetastar_unknown_ratio_max:="${THETASTAR_UNKNOWN_RATIO_MAX}" \
    #     thetastar_max_unk_run:="${THETASTAR_MAX_UNK_RUN}" \
    #     thetastar_unknown_total_max:="${THETASTAR_UNKNOWN_TOTAL_MAX}" \
    #     thetastar_free_th:="${THETASTAR_FREE_TH}" \
    #     thetastar_lethal_th:="${THETASTAR_LETHAL_TH}" \
    #     thetastar_lambda_dyn:="${THETASTAR_LAMBDA_DYN}" \
    #     robot_radius:="${ROBOT_RADIUS}" &
    # BG_PIDS+=($!)
    echo "✅ 导航栈已启动 (PID: ${BG_PIDS[-1]})"

    # 重要：roslaunch 在后台失败时，脚本不会立刻退出；这里做一次节点存在性检查。
    sleep 2
    if ! rosnode list 2>/dev/null | grep -Fq "/move_base_flex"; then
        echo "❌ 未检测到 /move_base_flex 节点，move_base_flex 可能启动失败或已崩溃"
        echo "   快速诊断："
        echo "     rospack find mbf_costmap_nav"
        echo "     rospack find teb_local_planner"
        echo "     rosnode list | grep move_base"
        echo "     roswtf"
        echo "   常见原因：缺少 move_base_flex/teb 依赖、TF(map/odom/base_footprint)不完整、costmap 参数加载失败"
        echo "   日志目录：~/.ros/log/latest/"
    fi

    sleep 1
fi

# 3.5 探索规划器（如果启用）
if [ "$ENABLE_EXPLORATION" = "1" ]; then
    echo ""
    echo "========================================="
    echo "[5/6] 启动前沿探索规划器"
    echo "========================================="
    echo "  规划器类型: ${EXPLORER_PLANNER_TYPE}"

    roslaunch ydm_exploration_planner ydm_exploration.launch \
        global_costmap_topic:=/ydm/global_costmap_inflated \
        global_static_topic:=/ydm/global_static \
        global_dyn_topic:=/ydm/global_dyn \
        map_frame:="${FRAME_ID}" \
        base_frame:=base_footprint \
        planner_type:="${EXPLORER_PLANNER_TYPE}" \
        publish_move_base_goal:=true \
        move_base_goal_topic:=/move_base_simple/goal &
    BG_PIDS+=($!)
    echo "✅ 探索规划器已启动 (PID: ${BG_PIDS[-1]})"
    sleep 1
fi

# 3.6 RViz（如果启用，前台运行）
if [ "$ENABLE_RVIZ" = "1" ]; then
    echo ""
    echo "========================================="
    echo "[6/6] 启动 RViz 可视化"
    echo "========================================="
    sleep 1

    RVIZ_CONFIG="$SCRIPT_DIR/ros_ws/src/ydm_octomap_bridge/rviz/ydm_all_in_one.rviz"
    if [[ -f "$RVIZ_CONFIG" ]]; then
        echo "使用配置文件: $RVIZ_CONFIG"
        rosrun rviz rviz -d "$RVIZ_CONFIG"
    else
        echo "⚠️  未找到 RViz 配置文件，使用默认配置"
        rosrun rviz rviz
    fi
else
    echo ""
    echo "========================================="
    echo "✅ 所有模块已启动（后台运行）"
    echo "========================================="
    echo "按 Ctrl+C 停止所有模块"
    wait
fi
