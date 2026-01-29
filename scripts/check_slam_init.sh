#!/usr/bin/env bash
# 检查 SLAM 初始化状态

echo "===================================="
echo "检查 SLAM 初始化状态"
echo "===================================="
echo ""

# 1. 检查 SLAM 节点是否运行
echo "[1] SLAM 节点状态:"
if rosnode list 2>/dev/null | grep -q orbslam3_rgbd; then
    echo "  ✅ orbslam3_rgbd 节点运行中"
else
    echo "  ❌ orbslam3_rgbd 节点未运行"
    exit 1
fi
echo ""

# 2. 检查相机位姿发布（最关键的指标）
echo "[2] 相机位姿发布 (camera_pose):"
POSE_HZ=$(timeout 3 rostopic hz /ydm/camera_pose 2>&1 | grep "average rate:" | head -1 | awk '{print $3}')
if [ -n "$POSE_HZ" ]; then
    echo "  ✅ camera_pose 正在发布"
    echo "     频率: $POSE_HZ Hz (正常应为 ~10 Hz)"

    # 检查位姿数据
    POSE_DATA=$(timeout 1 rostopic echo -n 1 /ydm/camera_pose 2>/dev/null)
    if [ -n "$POSE_DATA" ]; then
        FRAME=$(echo "$POSE_DATA" | grep "frame_id:" | awk '{print $2}' | tr -d '"')
        POS_X=$(echo "$POSE_DATA" | grep -A 3 "position:" | grep "x:" | awk '{print $2}')
        POS_Y=$(echo "$POSE_DATA" | grep -A 3 "position:" | grep "y:" | awk '{print $2}')
        POS_Z=$(echo "$POSE_DATA" | grep -A 3 "position:" | grep "z:" | awk '{print $2}')
        echo "     坐标系: $FRAME"
        echo "     位置: ($POS_X, $POS_Y, $POS_Z)"
        echo ""
        echo "  🎉 SLAM 已成功初始化并正在跟踪！"
    fi
else
    echo "  ❌ camera_pose 未发布"
    echo "     原因: SLAM 可能处于 LOST 状态或未初始化"
    echo "     解决: 手动移动机器人让 SLAM 初始化"
    echo ""
    echo "  ⚠️  SLAM 未初始化"
    exit 1
fi
echo ""

# 3. 检查点云发布
echo "[3] 点云发布状态:"
CLOUD_HZ=$(timeout 3 rostopic hz /ydm/static_cloud_cam 2>&1 | grep "average rate:" | head -1 | awk '{print $3}')
if [ -n "$CLOUD_HZ" ]; then
    echo "  ✅ 静态点云发布正常"
    echo "     频率: $CLOUD_HZ Hz"
else
    echo "  ⚠️  静态点云未发布（可能还在初始化）"
fi
echo ""

# 4. 检查 TF 树
echo "[4] TF 树状态:"

# 检查 odom -> base_footprint
echo "  检查 odom -> base_footprint:"
if timeout 0.5 rosrun tf tf_echo odom base_footprint 2>&1 | grep -q "Translation:"; then
    echo "    ✅ 变换存在"
else
    echo "    ❌ 变换不存在"
    echo "       提示: 运行 ./fix_odom_tf.sh"
fi

# 检查 map -> odom
echo "  检查 map -> odom:"
if timeout 0.5 rosrun tf tf_echo map odom 2>&1 | grep -q "Translation:"; then
    echo "    ✅ 变换存在"
    MAP_ODOM_OK=1
else
    echo "    ❌ 变换不存在"
    echo "       原因: map_odom_tf_bridge 需要 camera_pose + odom->camera"
    MAP_ODOM_OK=0
fi

# 检查完整的 map -> base_footprint 链
if [ "$MAP_ODOM_OK" = "1" ]; then
    echo "  检查 map -> base_footprint (完整链):"
    if timeout 0.5 rosrun tf tf_echo map base_footprint 2>&1 | grep -q "Translation:"; then
        echo "    ✅ 完整 TF 链正常"
        echo ""
        echo "  🎉 TF 树完整，导航系统可用！"
    else
        echo "    ❌ 完整链断裂"
    fi
fi
echo ""

# 5. 检查代价地图
echo "[5] 代价地图状态:"
if timeout 1 rostopic echo -n 1 /ydm/global_costmap_inflated &>/dev/null; then
    echo "  ✅ 全局代价地图发布正常"
else
    echo "  ❌ 全局代价地图未发布"
fi
echo ""

# 6. 总结
echo "===================================="
echo "初始化状态总结"
echo "===================================="
echo ""

if [ -n "$POSE_HZ" ] && [ "$MAP_ODOM_OK" = "1" ]; then
    echo "✅ SLAM 已完全初始化，系统就绪！"
    echo ""
    echo "下一步:"
    echo "  1. 在 RViz 中点击 '2D Nav Goal' 设置导航目标"
    echo "  2. 机器人应该开始自主导航"
    echo ""
elif [ -n "$POSE_HZ" ]; then
    echo "⚠️  SLAM 已初始化，但 TF 树不完整"
    echo ""
    echo "需要修复:"
    echo "  1. 确保 odom TF 发布器运行: ./fix_odom_tf.sh"
    echo "  2. 等待 map_odom_tf_bridge 初始化 (约 5-10 秒)"
    echo "  3. 重新运行此脚本验证"
    echo ""
else
    echo "❌ SLAM 未初始化"
    echo ""
    echo "初始化步骤:"
    echo "  1. 确保 Gazebo 和机器人已启动"
    echo "  2. 手动移动机器人:"
    echo "     rosrun teleop_twist_keyboard teleop_twist_keyboard.py"
    echo "  3. 缓慢移动（前进/后退/旋转）"
    echo "  4. 观察此脚本输出，等待 camera_pose 开始发布"
    echo ""
fi
