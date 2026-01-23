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

# ========================================
# YDM-SLAM 动态概率配置
# ========================================
export YDM_YOLO_MODEL_PATH="$SCRIPT_DIR/models/yolo11s-seg.onnx"
export YDM_FORCE_YOLO_ONLY_FRAMES=0

# 低频观测（统一步长）
export YDM_OBS_STRIDE=2
export YDM_OBS_WARMUP_FRAMES=30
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

# 动态概率可视化
export YDM_DRAW_DYNPROB=${YDM_DRAW_DYNPROB:-1}
export YDM_DYN_CULL_MODE=${YDM_DYN_CULL_MODE:-soft}
export YDM_DYNPROB_TAU_DROP=0.75

# 动态概率日志
export YDM_DYNPROB_LOG=${YDM_DYNPROB_LOG:-1}
export YDM_DYNPROB_MASK_STATS=${YDM_DYNPROB_MASK_STATS:-1}
export YDM_DYNPROB_LOG_PATH=${YDM_DYNPROB_LOG_PATH:-/tmp/ydm_dynprob.log}

# ROS 坐标系转换模式
export YDM_ROS_TRANSFORM_MODE=${YDM_ROS_TRANSFORM_MODE:-CAMERA_OPTICAL}

# 调试可视化
export YDM_VIEW_DEBUG=1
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
export YDM_DEBUG_SCHED=1

# 抑制裂纹/闪烁
export YDM_DEPTH_EDGE_TH=0.15
export YDM_VALID_ERODE=2
export YDM_BG_GRAD_TH=10

# 动态物体检测参数
export YDM_OVERLAP_DYNAMIC_TH=0.2
export YDM_REFINE_DILATE=7

# 调试输出
export YDM_DEBUG_DYNAMIC=0
export YDM_VERBOSE=1
export YDM_REF_DEBUG=1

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
export YDM_PERF_TIMING=${YDM_PERF_TIMING:-1}
export YDM_PERF_TIMING_WINDOW=${YDM_PERF_TIMING_WINDOW:-10}

# FlowNet异步执行
export YDM_FLOWNET_ASYNC=${YDM_FLOWNET_ASYNC:-1}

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

# 启动选项
ENABLE_OCTOMAP="${ENABLE_OCTOMAP:-1}"
ENABLE_KEYBOARD="${ENABLE_KEYBOARD:-1}"

echo "启动配置:"
echo "  [1] ORB-SLAM3 with YDM"
echo "  [2] OctoMap Server: $([ "$ENABLE_OCTOMAP" = "1" ] && echo "✅ 启用" || echo "❌ 禁用")"
echo "  [3] Keyboard Teleop: $([ "$ENABLE_KEYBOARD" = "1" ] && echo "✅ 启用" || echo "❌ 禁用")"
echo ""
echo "提示: 设置环境变量可以控制启动项:"
echo "  ENABLE_OCTOMAP=0 ./run_gazebo_turtlebot.sh  # 禁用OctoMap"
echo "  ENABLE_KEYBOARD=0 ./run_gazebo_turtlebot.sh # 禁用键盘控制"
echo ""

# ========================================
# 启动各个节点
# ========================================

# 1. 后台启动 Keyboard Teleop（如果启用）
if [ "$ENABLE_KEYBOARD" = "1" ]; then
    echo "启动键盘控制节点 (使用 i/j/k/l/u/o/m/,/. 控制)..."
    # 在新终端中启动键盘控制
    if command -v gnome-terminal &> /dev/null; then
        gnome-terminal -- bash -c "source $ROS_SETUP; rosrun turtlebot3_teleop turtlebot3_teleop_key || rosrun teleop_twist_keyboard teleop_twist_keyboard.py; exec bash" &
    elif command -v xterm &> /dev/null; then
        xterm -e "bash -c 'source $ROS_SETUP; rosrun turtlebot3_teleop turtlebot3_teleop_key || rosrun teleop_twist_keyboard teleop_twist_keyboard.py; exec bash'" &
    else
        echo "⚠️  未找到 gnome-terminal 或 xterm，跳过键盘控制"
        echo "   可手动运行: rosrun turtlebot3_teleop turtlebot3_teleop_key"
    fi
    TELEOP_PID=$!
    sleep 1
else
    TELEOP_PID=""
fi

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
sleep 5

# 检查SLAM进程是否还在运行
if ! kill -0 $SLAM_PID 2>/dev/null; then
    echo "❌ YDM-SLAM 启动失败，请检查错误信息"
    exit 1
fi

# 等待 YDM-SLAM 开始发布 TF 和话题
echo "等待 YDM-SLAM 发布 TF 和点云话题..."
MAX_WAIT=30
WAITED=0
while [ $WAITED -lt $MAX_WAIT ]; do
    # 检查是否有 TF 发布
    if timeout 1 rostopic echo -n 1 /tf &>/dev/null; then
        if timeout 1 rostopic echo -n 1 /ydm/static_cloud_cam &>/dev/null; then
            echo "✅ YDM-SLAM 已开始发布数据"
            break
        fi
    fi
    echo "  等待中... ($WAITED/$MAX_WAIT 秒)"
    sleep 2
    WAITED=$((WAITED + 2))
done

if [ $WAITED -ge $MAX_WAIT ]; then
    echo "⚠️  警告: YDM-SLAM 初始化超时"
    echo "   TF 可能还没有发布，move_base 可能会报错"
    echo "   建议: 在 Gazebo 中移动机器人以触发 SLAM 初始化"
fi

# 3. 启动 ROS 可视化栈 (OctoMap + move_base + RViz)
if [ "$ENABLE_OCTOMAP" = "1" ]; then
    echo ""
    echo "========================================="
    echo "启动 ROS 可视化栈:"
    echo "  • OctoMap Server"
    echo "  • move_base (导航)"
    echo "  • RViz (可视化)"
    echo "========================================="
    echo ""
    
    # 检查是否有编译好的catkin workspace
    CATKIN_SETUP="$SCRIPT_DIR/ros_ws/devel/setup.bash"
    if [[ -f "$CATKIN_SETUP" ]]; then
        source "$CATKIN_SETUP"
        
        # 使用完整的 ydm_all_in_one.launch
        if rospack find ydm_octomap_bridge &>/dev/null; then
            echo "使用 ydm_all_in_one.launch (OctoMap + move_base + RViz)..."
            roslaunch ydm_octomap_bridge ydm_all_in_one.launch \
              frame_id:=map \
              robot_base_frame:=base_footprint
        else
            echo "⚠️  未找到 ydm_octomap_bridge，使用简化版..."
            if [[ -f "$SCRIPT_DIR/ros_ws/octomap_server.launch" ]]; then
                roslaunch "$SCRIPT_DIR/ros_ws/octomap_server.launch" &
                sleep 2
                rosrun rviz rviz &
                wait
            fi
        fi
    else
        echo "⚠️  Catkin workspace 未编译，使用简化版..."
        echo "   提示: 运行 'cd ros_ws && catkin_make' 以获得完整功能"
        
        if [[ -f "$SCRIPT_DIR/ros_ws/octomap_server.launch" ]]; then
            roslaunch "$SCRIPT_DIR/ros_ws/octomap_server.launch" &
            sleep 2
            rosrun rviz rviz &
            wait
        fi
    fi
else
    echo "OctoMap 已禁用，YDM-SLAM 正在运行..."
    echo "按 Ctrl+C 停止"
    
    # 捕获退出信号
    trap "echo ''; echo '正在停止...'; kill $SLAM_PID $TELEOP_PID 2>/dev/null || true; exit 0" SIGINT SIGTERM
    wait $SLAM_PID
fi
