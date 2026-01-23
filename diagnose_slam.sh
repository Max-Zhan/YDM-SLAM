#!/usr/bin/env bash
# YDM-SLAM 启动诊断工具

echo "========================================="
echo "YDM-SLAM Gazebo 启动诊断"
echo "========================================="
echo ""

source /opt/ros/noetic/setup.bash 2>/dev/null || true

# 1. 检查 ROS Master
echo "1. 检查 ROS Master:"
echo "-------------------------------------------"
if ! rosnode list &>/dev/null; then
    echo "❌ ROS Master 未运行"
    echo "   请先启动: roscore 或 Gazebo"
    exit 1
else
    echo "✅ ROS Master 运行中"
fi
echo ""

# 2. 检查 Gazebo 相机话题
echo "2. 检查 Gazebo 相机话题:"
echo "-------------------------------------------"
echo "可用的图像话题:"
rostopic list 2>/dev/null | grep -E "image|depth|rgb|camera" || echo "⚠️  未找到图像话题"
echo ""

# 检查常见的相机话题
COMMON_TOPICS=(
    "/camera/color/image_raw"
    "/camera/depth/image_raw"
    "/realsense_gazebo_plugin/camera/color/image_raw"
    "/realsense_gazebo_plugin/camera/depth/image_raw"
    "/camera/rgb/image_raw"
    "/camera/depth_registered/image_raw"
)

echo "检查常见话题:"
for topic in "${COMMON_TOPICS[@]}"; do
    if rostopic list 2>/dev/null | grep -q "^${topic}$"; then
        echo "  ✅ $topic"
        # 获取话题信息
        rostopic info "$topic" 2>/dev/null | grep "Type:" | head -1
    else
        echo "  ❌ $topic (不存在)"
    fi
done
echo ""

# 3. 检查图像尺寸和频率
echo "3. 检查图像发布情况:"
echo "-------------------------------------------"
RGB_TOPICS=$(rostopic list 2>/dev/null | grep -E "color/image_raw|rgb/image_raw" | head -1)
DEPTH_TOPICS=$(rostopic list 2>/dev/null | grep -E "depth/image_raw" | head -1)

if [ -n "$RGB_TOPICS" ]; then
    echo "RGB 话题: $RGB_TOPICS"
    timeout 3 rostopic hz "$RGB_TOPICS" 2>/dev/null || echo "  ⚠️  无法获取频率"
    echo "  图像尺寸:"
    timeout 2 rostopic echo -n 1 "$RGB_TOPICS" 2>/dev/null | grep -E "width|height" || echo "  ⚠️  无法读取"
else
    echo "❌ 未找到 RGB 话题"
fi
echo ""

if [ -n "$DEPTH_TOPICS" ]; then
    echo "Depth 话题: $DEPTH_TOPICS"
    timeout 3 rostopic hz "$DEPTH_TOPICS" 2>/dev/null || echo "  ⚠️  无法获取频率"
    echo "  图像尺寸:"
    timeout 2 rostopic echo -n 1 "$DEPTH_TOPICS" 2>/dev/null | grep -E "width|height" || echo "  ⚠️  无法读取"
else
    echo "❌ 未找到 Depth 话题"
fi
echo ""

# 4. 检查 YDM-SLAM 节点
echo "4. 检查 YDM-SLAM 节点:"
echo "-------------------------------------------"
if rosnode list 2>/dev/null | grep -q orbslam; then
    echo "✅ YDM-SLAM 节点运行中:"
    rosnode list | grep orbslam
    echo ""
    echo "订阅的话题:"
    rosnode info $(rosnode list | grep orbslam | head -1) 2>/dev/null | grep "Subscriptions:" -A 10 | head -11
else
    echo "❌ YDM-SLAM 节点未运行"
fi
echo ""

# 5. 检查 YDM 发布的话题
echo "5. 检查 YDM 点云话题:"
echo "-------------------------------------------"
YDM_TOPICS=$(rostopic list 2>/dev/null | grep ydm)
if [ -n "$YDM_TOPICS" ]; then
    echo "✅ YDM 话题:"
    echo "$YDM_TOPICS"
    echo ""
    for topic in $YDM_TOPICS; do
        echo "  $topic:"
        timeout 2 rostopic hz "$topic" 2>/dev/null || echo "    ⚠️  无数据发布"
    done
else
    echo "❌ YDM 话题未发布"
    echo "   可能原因:"
    echo "   - YDM-SLAM 未初始化（需要移动机器人）"
    echo "   - YDM_ROS=1 环境变量未设置"
    echo "   - SLAM 追踪失败"
fi
echo ""

# 6. 检查 TF 树
echo "6. 检查 TF 发布:"
echo "-------------------------------------------"
if timeout 1 rostopic echo -n 1 /tf &>/dev/null; then
    echo "✅ TF 正在发布"
    echo "最近的 TF 帧:"
    timeout 2 rostopic echo -n 1 /tf 2>/dev/null | grep -o 'frame_id: "[^"]*"' | sort -u | head -10
else
    echo "❌ TF 未发布"
fi
echo ""

# 7. 建议
echo "========================================="
echo "诊断建议:"
echo "========================================="
echo ""

if [ -z "$RGB_TOPICS" ] || [ -z "$DEPTH_TOPICS" ]; then
    echo "🔴 相机话题问题:"
    echo "   1. 检查 Gazebo 是否正常启动"
    echo "   2. 检查 Gazebo 世界文件中的 RealSense 插件配置"
    echo "   3. 运行: rostopic list | grep -E 'image|depth'"
    echo ""
fi

if ! rosnode list 2>/dev/null | grep -q orbslam; then
    echo "🔴 YDM-SLAM 未运行:"
    echo "   1. 检查 YDM-SLAM 终端是否有错误信息"
    echo "   2. 确认相机参数文件与 Gazebo 相机匹配"
    echo "   3. 检查词汇表文件是否存在"
    echo ""
fi

if rosnode list 2>/dev/null | grep -q orbslam && [ -z "$YDM_TOPICS" ]; then
    echo "🟡 YDM-SLAM 运行中但未发布点云:"
    echo "   1. SLAM 可能还未初始化"
    echo "   2. 在 Gazebo 中移动机器人以触发初始化"
    echo "   3. 确保环境有足够的纹理特征"
    echo "   4. 检查 YDM-SLAM 终端是否显示特征点数量"
    echo ""
fi

echo "💡 快速检查命令:"
echo "   rostopic list                    # 查看所有话题"
echo "   rostopic hz /ydm/static_cloud_cam  # 检查点云发布频率"
echo "   rosrun rqt_image_view rqt_image_view  # 可视化图像"
echo "   rosrun rqt_tf_tree rqt_tf_tree      # 可视化 TF 树"
echo ""
