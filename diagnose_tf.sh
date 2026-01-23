#!/usr/bin/env bash
# 诊断 TF 问题

echo "========================================="
echo "YDM-SLAM TF 诊断工具"
echo "========================================="
echo ""

source /opt/ros/noetic/setup.bash 2>/dev/null || true

echo "1. 检查 ROS 核心状态:"
echo "-------------------------------------------"
if ! rosnode list &>/dev/null; then
    echo "❌ ROS Master 未运行"
    echo "   请先启动: roscore"
    exit 1
else
    echo "✅ ROS Master 运行中"
fi
echo ""

echo "2. 检查 YDM-SLAM ROS 节点:"
echo "-------------------------------------------"
if rosnode list 2>/dev/null | grep -q orbslam; then
    echo "✅ ORB-SLAM3 节点已运行:"
    rosnode list | grep orbslam
else
    echo "❌ ORB-SLAM3 节点未找到"
    echo "   请确认 YDM-SLAM 已启动并设置 YDM_ROS=1"
fi
echo ""

echo "3. 检查 YDM 话题:"
echo "-------------------------------------------"
echo "静态点云: $(rostopic list 2>/dev/null | grep -c 'ydm/static_cloud')"
echo "动态点云: $(rostopic list 2>/dev/null | grep -c 'ydm/dynamic_cloud')"
echo "自由空间: $(rostopic list 2>/dev/null | grep -c 'ydm/free_space')"
echo "相机位姿: $(rostopic list 2>/dev/null | grep -c 'ydm/camera_pose')"

if rostopic list 2>/dev/null | grep -q 'ydm'; then
    echo "✅ YDM 话题已发布"
    rostopic list | grep ydm
else
    echo "❌ YDM 话题未找到"
    echo "   检查点:"
    echo "   - YDM-SLAM 是否以 YDM_ROS=1 启动？"
    echo "   - YDM-SLAM 是否以 YDM_WITH_ROS=1 编译？"
fi
echo ""

echo "4. 检查 TF 话题:"
echo "-------------------------------------------"
if rostopic list 2>/dev/null | grep -q '^/tf$'; then
    echo "✅ /tf 话题存在"
    echo "最近的 TF 消息:"
    timeout 2 rostopic echo -n 1 /tf 2>/dev/null | head -15 || echo "⚠️  无法读取 /tf 消息"
else
    echo "❌ /tf 话题不存在"
fi
echo ""

echo "5. 检查静态 TF:"
echo "-------------------------------------------"
if rostopic list 2>/dev/null | grep -q '^/tf_static$'; then
    echo "✅ /tf_static 话题存在"
    echo "静态 TF 坐标系:"
    timeout 2 rostopic echo -n 1 /tf_static 2>/dev/null | grep -o 'frame_id: "[^"]*"' | sort -u || echo "⚠️  无法读取静态 TF"
else
    echo "❌ /tf_static 话题不存在"
fi
echo ""

echo "6. 检查 TF 树结构:"
echo "-------------------------------------------"
echo "正在监听 TF 变换 (3秒)..."
sleep 3

# 尝试查看特定的变换
echo ""
echo "尝试查找 map -> camera 变换:"
timeout 1 rosrun tf tf_echo map camera 2>&1 | head -5 || echo "⚠️  map -> camera 未找到"

echo ""
echo "尝试查找 camera -> odom 变换:"
timeout 1 rosrun tf tf_echo camera odom 2>&1 | head -5 || echo "⚠️  camera -> odom 未找到"

echo ""
echo "尝试查找 odom -> base_footprint 变换:"
timeout 1 rosrun tf tf_echo odom base_footprint 2>&1 | head -5 || echo "⚠️  odom -> base_footprint 未找到"

echo ""
echo "========================================="
echo "诊断建议:"
echo "========================================="
echo ""
echo "如果 map -> camera 未找到:"
echo "  1. 确认 YDM-SLAM 编译时启用了 ROS:"
echo "     YDM_WITH_ROS=1 ./build.sh"
echo ""
echo "  2. 确认 YDM-SLAM 启动时设置了环境变量:"
echo "     export YDM_ROS=1"
echo "     ./run_dynamic.sh  或  ./Examples/ROS/rgbd_ros ..."
echo ""
echo "  3. 等待 YDM-SLAM 初始化完成（需要几秒钟）"
echo ""
echo "  4. 检查 YDM-SLAM 终端输出是否有:"
echo "     [RosBridge] Using CAMERA_OPTICAL transform"
echo ""
echo "如果其他 TF 未找到，运行:"
echo "  rosrun rqt_tf_tree rqt_tf_tree"
echo ""
