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
# YDM-SLAM 环境变量配置
# ========================================
# 加载集中式环境配置文件
source "$SCRIPT_DIR/config/ydm_env.sh"

echo ""
echo "========================================="
echo "YDM-SLAM Gazebo TurtleBot Configuration"
echo "========================================="
echo "RGB Topic:   $RGB_TOPIC"
echo "Depth Topic: $DEPTH_TOPIC"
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
USE_OCTOMAP_COSTMAP="${USE_OCTOMAP_COSTMAP:-1}"
if [ -z "${ENABLE_COSTMAP_BUILDER+x}" ]; then
    if [ "$USE_OCTOMAP_COSTMAP" = "1" ]; then
        ENABLE_COSTMAP_BUILDER="0"
    else
        ENABLE_COSTMAP_BUILDER="1"
    fi
else
    ENABLE_COSTMAP_BUILDER="${ENABLE_COSTMAP_BUILDER}"
fi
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

# 高度过滤参数（影响 OctoMap 和 2D Costmap 生成）
# 详细说明见 config/turtlebot3_height_config.sh
# TurtleBot3 Burger: 机器人高度 ~0.19m, 相机高度 0.30m
OCTOMAP_MIN_Z="${OCTOMAP_MIN_Z:-0.05}"    # OctoMap 最小高度（可视化用）
OCTOMAP_MAX_Z="${OCTOMAP_MAX_Z:-2.5}"     # OctoMap 最大高度（可视化用）
# NOTE: occupancy_min_z filters 2D projection (in map frame, z-up)
# Set higher (0.10) to reliably exclude floor even with sensor noise
OCTOMAP_OCC_MIN_Z="${OCTOMAP_OCC_MIN_Z:-0.10}"  # OctoMap->2D 投影最小高度
OCTOMAP_OCC_MAX_Z="${OCTOMAP_OCC_MAX_Z:-1.0}"   # OctoMap->2D 投影最大高度
OCTOMAP_PROB_HIT="${OCTOMAP_PROB_HIT:-0.70}"
OCTOMAP_PROB_MISS="${OCTOMAP_PROB_MISS:-0.40}"
OCTOMAP_CLAMP_MIN="${OCTOMAP_CLAMP_MIN:-0.12}"
OCTOMAP_CLAMP_MAX="${OCTOMAP_CLAMP_MAX:-0.97}"
OCTOMAP_COMPRESS="${OCTOMAP_COMPRESS:-1}"
OBSTACLE_MIN_Z="${OBSTACLE_MIN_Z:-0.05}"  # Costmap 障碍物最小高度（导航关键）
OBSTACLE_MAX_Z="${OBSTACLE_MAX_Z:-0.40}"  # Costmap 障碍物最大高度（导航关键，机器人高0.31m）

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
echo "  [4b] OctoMap->Costmap Relay: $([ "$USE_OCTOMAP_COSTMAP" = "1" ] && echo "✅" || echo "❌")"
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

# ========================================
# 3. 分阶段启动模块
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
echo "Phase 1: 启动地图构建基础设施"
echo "========================================="

# 3.1 TF 桥接（如果启用）
if [ "$ENABLE_TF_BRIDGE" = "1" ]; then
    echo "启动 TF 桥接 (map->odom)..."
    # For Gazebo simulation: use_identity=true makes map==odom (no SLAM drift issues)
    # This ensures costmap and robot position always match in Gazebo
    roslaunch ydm_octomap_bridge tf_bridge.launch \
        map_frame:="${FRAME_ID}" \
        odom_frame:="${ODOM_FRAME}" \
        camera_frame:="${YDM_ROS_CAMERA_FRAME}" \
        use_identity:=true &
    BG_PIDS+=($!)
    sleep 1
fi

# 3.2 OctoMap（如果启用）
if [ "$ENABLE_OCTOMAP" = "1" ]; then
    echo "启动 OctoMap Server (with VoxelGrid pre-filter)..."
    # For Gazebo with use_identity: use static_cloud_cam (camera frame) 
    # OctoMap will transform via TF chain: map(==odom)->base_footprint->camera
    # This avoids SLAM map origin misalignment issues
    #
    # IMPORTANT: pointcloud_min_z/max_z filter in SENSOR frame (camera optical: z=forward)
    # So we disable sensor-frame z-filter and rely on occupancy_min_z/max_z (in map frame)
    # for 2D projection floor removal.
    roslaunch ydm_octomap_bridge octomap_from_ydm.launch \
        frame_id:="${FRAME_ID}" \
        resolution:=0.20 \
        cloud_in:=/ydm/static_cloud_cam \
        max_range:=8.0 \
        raycast_range:=8.0 \
        enable_voxel_filter:=true \
        voxel_leaf_size:=0.20 \
        filter_speckles:=true \
        compress_map:="$(_bool "$OCTOMAP_COMPRESS")" \
        prob_hit:="${OCTOMAP_PROB_HIT}" \
        prob_miss:="${OCTOMAP_PROB_MISS}" \
        clamping_min:="${OCTOMAP_CLAMP_MIN}" \
        clamping_max:="${OCTOMAP_CLAMP_MAX}" \
        pointcloud_min_z:=-100.0 \
        pointcloud_max_z:=100.0 \
        occupancy_min_z:="${OCTOMAP_OCC_MIN_Z}" \
        occupancy_max_z:="${OCTOMAP_OCC_MAX_Z}" \
        enable_costmap_relay:="$(_bool "$USE_OCTOMAP_COSTMAP")" \
        enable_static_relay:="$(_bool "$USE_OCTOMAP_COSTMAP")" \
        projected_map_topic:="/projected_map" \
        costmap_global_topic:="/ydm/global_costmap_inflated" \
        costmap_local_topic:="/ydm/local_costmap_inflated" \
        global_static_topic:="/ydm/global_static" &
    BG_PIDS+=($!)
    sleep 1
fi

# 3.3 Costmap 构建器（如果启用）
if [ "$ENABLE_COSTMAP_BUILDER" = "1" ]; then
    echo "启动 2D Costmap 构建器..."
    roslaunch ydm_octomap_bridge grid_mapping.launch \
        global_frame:="${FRAME_ID}" \
        odom_frame:="${ODOM_FRAME}" \
        robot_base_frame:=base_footprint \
        robot_radius:="${ROBOT_RADIUS}" \
        max_range:=8.0 \
        obstacle_min_z:="${OBSTACLE_MIN_Z}" \
        obstacle_max_z:="${OBSTACLE_MAX_Z}" &
    BG_PIDS+=($!)
    sleep 2
fi

# ========================================
# 4. 执行 Warm-up (此时地图构建器已在监听)
# ========================================
echo ""
echo "========================================="
echo "Phase 2: 开始 360 度旋转预热 (Warm-up)"
echo "========================================="
echo "等待 2 秒确保地图节点就绪..."
sleep 2

echo "检查速度话题: ${CMD_VEL_TOPIC}"
if rostopic list 2>/dev/null | grep -Fqx "${CMD_VEL_TOPIC}"; then
    # 0.3 rad/s * 21s ~= 6.3 rad (约360度)
    rostopic pub -1 "${CMD_VEL_TOPIC}" geometry_msgs/Twist "linear:
  x: 0.0
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.2"

    echo "正在旋转构建初始地图..."
    sleep 25

    # Stop
    rostopic pub -1 "${CMD_VEL_TOPIC}" geometry_msgs/Twist "linear:
  x: 0.0
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.0"
    echo "✅ 预热完成，初始地图应已建立"
else
    echo "⚠️  跳过旋转: 未找到速度话题"
fi
sleep 1

# ========================================
# 5. 启动导航与决策模块
# ========================================
echo ""
echo "========================================="
echo "Phase 3: 启动导航与探索决策"
echo "========================================="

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

    # # Fully parameterized launch (preferred; keep defaults centralized in this script)
    # roslaunch ydm_move_base_demo move_base_flex_ydm.launch \
    #     cmd_vel_topic:=${CMD_VEL_TOPIC} \
    #     global_frame:=${FRAME_ID} \
    #     local_frame:=${ODOM_FRAME} \
    #     robot_base_frame:=base_footprint \
    #     use_ydm_inflated:=${USE_YDM_INFLATED_BOOL} \
    #     use_teb:=${USE_TEB_BOOL} \
    #     use_ydm_global_planner:=${USE_YDM_GLOBAL_PLANNER_BOOL} \
    #     global_costmap_topic:=/ydm/global_costmap_inflated \
    #     local_costmap_topic:=/ydm/local_costmap_inflated \
    #     thetastar_unknown_ratio_max:=${THETASTAR_UNKNOWN_RATIO_MAX} \
    #     thetastar_max_unk_run:=${THETASTAR_MAX_UNK_RUN} \
    #     thetastar_unknown_total_max:=${THETASTAR_UNKNOWN_TOTAL_MAX} \
    #     thetastar_free_th:=${THETASTAR_FREE_TH} \
    #     thetastar_lethal_th:=${THETASTAR_LETHAL_TH} \
    #     thetastar_lambda_dyn:=${THETASTAR_LAMBDA_DYN} \
    #     robot_radius:=${ROBOT_RADIUS} &
    # BG_PIDS+=($!)

    # Minimal launch (fallback)
    roslaunch ydm_move_base_demo move_base_flex_ydm.launch &
    BG_PIDS+=($!)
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
