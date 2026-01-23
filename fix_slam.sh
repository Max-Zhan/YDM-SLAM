#!/usr/bin/env bash
# YDM-SLAM 快速修复脚本

echo "========================================="
echo "YDM-SLAM 点云问题快速修复"
echo "========================================="
echo ""

# 检查当前状态
if ! rosnode list &>/dev/null; then
    echo "❌ ROS Master 未运行"
    echo "请先启动 Gazebo 和 TurtleBot"
    exit 1
fi

echo "正在分析问题..."
echo ""

# 检查相机话题
echo "1️⃣  检查相机话题配置:"
echo "-------------------------------------------"

# 查找实际的相机话题
ACTUAL_RGB=$(rostopic list 2>/dev/null | grep -E "(color|rgb)/image_raw" | head -1)
ACTUAL_DEPTH=$(rostopic list 2>/dev/null | grep -E "depth/image_raw" | head -1)

echo "实际的相机话题:"
echo "  RGB:   ${ACTUAL_RGB:-❌ 未找到}"
echo "  Depth: ${ACTUAL_DEPTH:-❌ 未找到}"
echo ""

if [ -z "$ACTUAL_RGB" ] || [ -z "$ACTUAL_DEPTH" ]; then
    echo "❌ 相机话题不存在！"
    echo ""
    echo "🔧 解决方法:"
    echo "   1. 检查 Gazebo 是否正常运行"
    echo "   2. 确认 TurtleBot 模型已加载 RealSense 插件"
    echo "   3. 查看所有图像话题: rostopic list | grep image"
    echo ""
    exit 1
fi

# 测试图像数据
echo "2️⃣  测试图像数据:"
echo "-------------------------------------------"
echo "测试 RGB 图像..."
if timeout 2 rostopic echo -n 1 "$ACTUAL_RGB" &>/dev/null; then
    echo "  ✅ RGB 图像正常"
    RGB_SIZE=$(timeout 2 rostopic echo -n 1 "$ACTUAL_RGB" 2>/dev/null | grep -E "width|height" | tr '\n' ' ')
    echo "  $RGB_SIZE"
else
    echo "  ❌ RGB 图像无数据"
fi

echo "测试 Depth 图像..."
if timeout 2 rostopic echo -n 1 "$ACTUAL_DEPTH" &>/dev/null; then
    echo "  ✅ Depth 图像正常"
    DEPTH_SIZE=$(timeout 2 rostopic echo -n 1 "$ACTUAL_DEPTH" 2>/dev/null | grep -E "width|height" | tr '\n' ' ')
    echo "  $DEPTH_SIZE"
else
    echo "  ❌ Depth 图像无数据"
fi
echo ""

# 检查 YDM-SLAM 节点
echo "3️⃣  检查 YDM-SLAM 状态:"
echo "-------------------------------------------"
if rosnode list 2>/dev/null | grep -q orbslam; then
    SLAM_NODE=$(rosnode list | grep orbslam | head -1)
    echo "✅ YDM-SLAM 节点运行中: $SLAM_NODE"
    echo ""
    
    # 检查订阅的话题
    echo "YDM-SLAM 订阅的话题:"
    SUBSCRIBED=$(rosnode info "$SLAM_NODE" 2>/dev/null | grep "Subscriptions:" -A 5 | grep -E "image_raw|depth")
    echo "$SUBSCRIBED"
    echo ""
    
    # 检查是否正确订阅
    if echo "$SUBSCRIBED" | grep -q "$ACTUAL_RGB" && echo "$SUBSCRIBED" | grep -q "$ACTUAL_DEPTH"; then
        echo "✅ 话题订阅正确"
    else
        echo "❌ 话题订阅不正确！"
        echo ""
        echo "🔧 需要修改 run_gazebo_turtlebot.sh:"
        echo "   RGB_TOPIC=\"$ACTUAL_RGB\""
        echo "   DEPTH_TOPIC=\"$ACTUAL_DEPTH\""
    fi
else
    echo "❌ YDM-SLAM 节点未运行"
    echo ""
    echo "🔧 请重新启动: ./run_gazebo_turtlebot.sh"
    exit 1
fi
echo ""

# 检查 YDM 输出
echo "4️⃣  检查 YDM 点云输出:"
echo "-------------------------------------------"
if rostopic list 2>/dev/null | grep -q "/ydm/static_cloud_cam"; then
    echo "✅ YDM 点云话题存在"
    
    # 检查是否有数据
    echo "检查点云发布频率 (3秒)..."
    HZ_OUTPUT=$(timeout 3 rostopic hz /ydm/static_cloud_cam 2>&1)
    
    if echo "$HZ_OUTPUT" | grep -q "average rate"; then
        echo "✅ 点云正在发布"
        echo "$HZ_OUTPUT" | grep "average rate"
    else
        echo "⚠️  点云话题存在但无数据"
        echo ""
        echo "🔧 可能原因:"
        echo "   1. SLAM 还未初始化 → 移动机器人触发初始化"
        echo "   2. 环境缺少特征 → 在 Gazebo 中添加更多物体"
        echo "   3. 深度图质量差 → 检查深度相机配置"
    fi
else
    echo "❌ YDM 点云话题不存在"
    echo ""
    echo "🔧 可能原因:"
    echo "   1. YDM_ROS=1 未设置 (检查脚本)"
    echo "   2. SLAM 追踪失败 (查看 SLAM 终端错误)"
    echo "   3. 相机话题不匹配 (使用上述建议修改)"
fi
echo ""

# 检查 TF
echo "5️⃣  检查 TF 树:"
echo "-------------------------------------------"
if timeout 1 rosrun tf tf_echo map base_footprint &>/dev/null; then
    echo "✅ TF 树完整 (map -> base_footprint)"
else
    echo "⚠️  TF 树不完整"
    if ! timeout 1 rostopic echo -n 1 /tf 2>/dev/null | grep -q "frame_id: \"map\""; then
        echo "   ❌ map frame 不存在 (SLAM 未初始化)"
        echo "   → 移动机器人以触发 SLAM 初始化"
    fi
fi
echo ""

# 总结和建议
echo "========================================="
echo "📋 总结和建议"
echo "========================================="
echo ""

# 生成修复命令
if [ -n "$ACTUAL_RGB" ] && [ -n "$ACTUAL_DEPTH" ]; then
    cat > /tmp/ydm_fix_topics.sh << EOF
#!/usr/bin/env bash
# 自动生成的话题修复脚本

export RGB_TOPIC="$ACTUAL_RGB"
export DEPTH_TOPIC="$ACTUAL_DEPTH"

echo "已设置正确的相机话题:"
echo "  RGB_TOPIC=\$RGB_TOPIC"
echo "  DEPTH_TOPIC=\$DEPTH_TOPIC"
echo ""
echo "现在运行: ./run_gazebo_turtlebot.sh"
EOF
    chmod +x /tmp/ydm_fix_topics.sh
    
    echo "✅ 话题修复脚本已生成:"
    echo "   source /tmp/ydm_fix_topics.sh"
    echo "   ./run_gazebo_turtlebot.sh"
    echo ""
fi

echo "💡 调试技巧:"
echo "   1. 实时查看图像:"
echo "      rosrun rqt_image_view rqt_image_view"
echo ""
echo "   2. 监控点云发布:"
echo "      rostopic hz /ydm/static_cloud_cam"
echo ""
echo "   3. 查看 SLAM 特征点:"
echo "      # YDM-SLAM 窗口会显示特征点和追踪状态"
echo ""
echo "   4. 移动机器人触发初始化:"
echo "      # 使用键盘控制 (i/j/k/l) 缓慢移动"
echo "      # 或在 Gazebo 中拖动机器人"
echo ""
