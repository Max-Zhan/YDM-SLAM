#!/usr/bin/env bash
# 验证 TF 树结构是否正确配置

echo "========================================="
echo "检查 TF 树结构"
echo "========================================="
echo ""

source /opt/ros/noetic/setup.bash
if [[ -f "/home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws/devel/setup.bash" ]]; then
    source "/home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws/devel/setup.bash"
fi

echo "等待 TF 发布..."
sleep 3

echo ""
echo "期望的 TF 树结构:"
echo "-------------------------------------------"
echo "map (YDM-SLAM 全局地图)"
echo " ├─ camera (YDM-SLAM 发布 - 当追踪成功时)"
echo " └─ odom (静态TF: map->odom)"
echo "     └─ base_footprint (Gazebo 动态发布)"
echo "         ├─ base_link (Gazebo/URDF)"
echo "         └─ camera (静态TF: base_footprint->camera)"
echo ""

echo "1. 列出所有可用的 TF 坐标系:"
echo "-------------------------------------------"
rostopic echo -n 1 /tf_static 2>/dev/null | grep -o 'frame_id: "[^"]*"' | sort -u || echo "等待 TF 发布..."
echo ""

echo "2. 检查 map -> camera (YDM-SLAM 应该发布这个):"
echo "-------------------------------------------"
timeout 2 rostopic echo -n 1 /tf | grep -A 5 "frame_id: \"map\"" || echo "⚠️  map -> camera 未找到 (YDM-SLAM 可能还未初始化或追踪)"
echo ""

echo "3. 检查 map -> odom 转换:"
echo "-------------------------------------------"
rosrun tf tf_echo map odom 2>/dev/null | head -10 &
ECHO_PID=$!
sleep 2
kill $ECHO_PID 2>/dev/null || true
echo ""

echo "4. 检查 odom -> base_footprint 转换 (Gazebo 动态):"
echo "-------------------------------------------"
rosrun tf tf_echo odom base_footprint 2>/dev/null | head -10 &
ECHO_PID=$!
sleep 2
kill $ECHO_PID 2>/dev/null || true
echo ""

echo "5. 检查 base_footprint -> camera 转换:"
echo "-------------------------------------------"
rosrun tf tf_echo base_footprint camera 2>/dev/null | head -10 &
ECHO_PID=$!
sleep 2
kill $ECHO_PID 2>/dev/null || true
echo ""

echo "6. 检查完整链路 map -> base_footprint:"
echo "-------------------------------------------"
rosrun tf tf_echo map base_footprint 2>/dev/null | head -10 &
ECHO_PID=$!
sleep 2
kill $ECHO_PID 2>/dev/null || true
echo ""

echo "========================================="
echo "可视化工具:"
echo "========================================="
echo "运行以下命令查看 TF 树:"
echo "  rosrun rqt_tf_tree rqt_tf_tree"
echo "  rosrun tf view_frames && xdg-open frames.pdf"
echo ""

