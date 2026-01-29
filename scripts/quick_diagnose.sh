#!/usr/bin/env bash
# 快速诊断机器人无法移动的问题

echo "========================================="
echo "快速诊断: 机器人无法移动"
echo "========================================="
echo ""

# 1. 检查关键TF
echo "[1] 检查 TF 树:"
if timeout 2 rosrun tf tf_echo map odom &>/dev/null; then
    echo "  ✅ map → odom (正常)"
else
    echo "  ❌ map → odom (缺失) - 这是主要问题!"
    echo "     解决: 确保 map_odom_tf_bridge 节点运行"
    echo "     检查: rosnode list | grep map_odom_tf_bridge"
fi

if timeout 2 rosrun tf tf_echo odom base_footprint &>/dev/null; then
    echo "  ✅ odom → base_footprint (正常)"
else
    echo "  ❌ odom → base_footprint (缺失)"
    echo "     解决: 确保 Gazebo 和 robot_state_publisher 运行"
fi

if timeout 2 rosrun tf tf_echo map rgbd_camera_color_optical_frame &>/dev/null; then
    echo "  ✅ map → camera (正常)"
else
    echo "  ❌ map → camera (缺失)"
    echo "     解决: 确保 YDM-SLAM 已初始化并发布 /ydm/camera_pose"
fi

echo ""

# 2. 检查关键话题
echo "[2] 检查关键话题:"
TOPICS=(
    "/ydm/camera_pose"
    "/ydm/static_cloud_cam"
    "/ydm/static_cloud_map"
    "/move_base/local_costmap/costmap"
    "/cmd_vel"
)

for topic in "${TOPICS[@]}"; do
    if timeout 2 rostopic echo -n 1 "$topic" &>/dev/null; then
        echo "  ✅ $topic"
    else
        echo "  ❌ $topic (无数据)"
    fi
done

echo ""

# 3. 检查 move_base 状态
echo "[3] 检查 move_base:"
if rosnode list 2>/dev/null | grep -q "/move_base"; then
    echo "  ✅ move_base 节点运行中"

    # 检查是否有目标
    GOAL_STATUS=$(timeout 2 rostopic echo -n 1 /move_base/status 2>/dev/null | grep "status:" | tail -1)
    if echo "$GOAL_STATUS" | grep -q "status: 1"; then
        echo "  ✅ 有活动导航目标"
    else
        echo "  ⚠️  没有活动目标 - 在RViz中设置 2D Nav Goal"
    fi
else
    echo "  ❌ move_base 节点未运行"
fi

echo ""

# 4. 检查速度指令
echo "[4] 检查速度指令:"
CMD_VEL=$(timeout 2 rostopic echo -n 1 /cmd_vel 2>/dev/null)
if [ -n "$CMD_VEL" ]; then
    LINEAR=$(echo "$CMD_VEL" | grep -A 1 "linear:" | grep "x:" | awk '{print $2}')
    ANGULAR=$(echo "$CMD_VEL" | grep -A 2 "angular:" | grep "z:" | awk '{print $2}')
    echo "  线速度: $LINEAR m/s"
    echo "  角速度: $ANGULAR rad/s"

    if [ "$LINEAR" = "0.0" ] && [ "$ANGULAR" = "0.0" ]; then
        echo "  ⚠️  速度为零 - local planner 可能失败"
    else
        echo "  ✅ 有非零速度指令"
    fi
else
    echo "  ❌ 没有速度指令发布"
fi

echo ""

# 5. 检查 local costmap 配置
echo "[5] 检查 local costmap 配置:"
GLOBAL_FRAME=$(rosparam get /move_base/local_costmap/global_frame 2>/dev/null)
echo "  global_frame: $GLOBAL_FRAME"

if [ "$GLOBAL_FRAME" = "odom" ]; then
    echo "  ℹ️  local costmap 使用 odom 坐标系"
    echo "     需要 map→odom TF 才能与全局规划器对齐"
fi

echo ""

# 6. 总结和建议
echo "========================================="
echo "诊断总结"
echo "========================================="
echo ""

# 检查最可能的问题
HAS_MAP_ODOM=0
HAS_CAMERA_POSE=0
HAS_MOVE_BASE=0

if timeout 2 rosrun tf tf_echo map odom &>/dev/null; then
    HAS_MAP_ODOM=1
fi

if timeout 2 rostopic echo -n 1 /ydm/camera_pose &>/dev/null; then
    HAS_CAMERA_POSE=1
fi

if rosnode list 2>/dev/null | grep -q "/move_base"; then
    HAS_MOVE_BASE=1
fi

if [ $HAS_MAP_ODOM -eq 0 ]; then
    echo "❌ 主要问题: map→odom TF 缺失"
    echo ""
    echo "解决方案:"
    echo "  1. 检查 map_odom_tf_bridge 节点:"
    echo "     rosnode list | grep map_odom_tf_bridge"
    echo ""
    echo "  2. 如果节点不存在，检查 launch 文件:"
    echo "     确保 enable_map_odom_bridge:=true"
    echo ""
    echo "  3. 检查 /ydm/camera_pose 是否发布:"
    echo "     rostopic echo /ydm/camera_pose"
    echo ""
    echo "  4. 如果 camera_pose 未发布，需要移动机器人初始化 SLAM"
    echo ""
elif [ $HAS_CAMERA_POSE -eq 0 ]; then
    echo "❌ 主要问题: SLAM 未初始化"
    echo ""
    echo "解决方案:"
    echo "  1. 在 Gazebo 中手动移动机器人 (键盘控制或拖动)"
    echo "  2. 等待 SLAM 初始化并开始发布 /ydm/camera_pose"
    echo "  3. 观察 YDM-SLAM 终端输出，确认跟踪状态"
    echo ""
elif [ $HAS_MOVE_BASE -eq 0 ]; then
    echo "❌ 主要问题: move_base 未运行"
    echo ""
    echo "解决方案:"
    echo "  重新启动系统: ./run_gazebo_turtlebot.sh"
    echo ""
else
    echo "✅ 基础设施正常"
    echo ""
    echo "可能的问题:"
    echo "  1. 没有设置导航目标 - 在 RViz 中点击 '2D Nav Goal'"
    echo "  2. local costmap 全是障碍物 - 检查 OctoMap 是否正确"
    echo "  3. 全局规划失败 - 目标点可能在障碍物内"
    echo ""
    echo "进一步诊断:"
    echo "  ./diagnose_local_planner.sh"
    echo "  ./diagnose_octomap_walls.sh"
fi

echo ""
echo "========================================="
