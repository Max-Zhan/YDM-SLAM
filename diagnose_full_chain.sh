#!/usr/bin/env bash
# 深度诊断: 从 Gazebo 到导航的完整链路检查

set -euo pipefail

echo "=========================================="
echo " 完整系统链路诊断"
echo "=========================================="
echo ""

source /opt/ros/noetic/setup.bash
if [[ -f "./ros_ws/devel/setup.bash" ]]; then
    source "./ros_ws/devel/setup.bash"
fi

# 颜色输出
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

check_topic() {
    local topic=$1
    local desc=$2
    if timeout 2 rostopic hz "$topic" 2>&1 | grep -q "average rate"; then
        rate=$(timeout 2 rostopic hz "$topic" 2>&1 | grep "average rate" | awk '{print $3}')
        echo -e "  ${GREEN}✅${NC} $desc: ${rate} Hz"
        return 0
    else
        echo -e "  ${RED}❌${NC} $desc: 无数据"
        return 1
    fi
}

echo "=========================================="
echo " 层级1: Gazebo 模拟器"
echo "=========================================="
echo ""

echo "[1.1] 检查 Gazebo 进程..."
if pgrep -x gzserver > /dev/null; then
    echo -e "  ${GREEN}✅${NC} gzserver 运行中"
else
    echo -e "  ${RED}❌${NC} gzserver 未运行"
    echo "     解决: 先启动 Gazebo"
    echo "     roslaunch turtlebot3_gazebo turtlebot3_house.launch"
    exit 1
fi

if pgrep -x gzclient > /dev/null; then
    echo -e "  ${GREEN}✅${NC} gzclient 运行中"
else
    echo -e "  ${YELLOW}⚠️${NC}  gzclient 未运行 (GUI 未启动，但不影响功能)"
fi
echo ""

echo "[1.2] 检查 Gazebo 相机话题..."
check_topic "/realsense_gazebo_plugin/camera/color/image_raw" "RGB 图像" || {
    echo ""
    echo -e "  ${RED}问题根源: Gazebo 相机未发布图像${NC}"
    echo "  可能原因:"
    echo "    1. Gazebo 世界文件中没有加载 TurtleBot 模型"
    echo "    2. RealSense 插件未正确加载"
    echo "    3. Gazebo 仿真暂停 (检查 GUI 左下角暂停按钮)"
    echo ""
    echo "  解决方法:"
    echo "    1. 检查 Gazebo GUI 是否显示机器人"
    echo "    2. 点击 Gazebo 播放按钮 (▶️)"
    echo "    3. 运行: rostopic list | grep realsense"
    echo "    4. 重启 Gazebo:"
    echo "       pkill -9 gazebo"
    echo "       ./run_gazebo_turtlebot.sh"
    exit 1
}
check_topic "/realsense_gazebo_plugin/camera/depth/image_raw" "深度图像"
echo ""

echo "=========================================="
echo " 层级2: YDM-SLAM"
echo "=========================================="
echo ""

echo "[2.1] 检查 SLAM 节点..."
if rosnode list | grep -q "orbslam3_rgbd"; then
    echo -e "  ${GREEN}✅${NC} SLAM 节点运行中"
else
    echo -e "  ${RED}❌${NC} SLAM 节点未运行"
    exit 1
fi
echo ""

echo "[2.2] 检查 SLAM 初始化状态..."
check_topic "/ydm/camera_pose" "相机位姿" || {
    echo ""
    echo -e "  ${RED}问题: SLAM 未初始化${NC}"
    echo "  原因: SLAM 需要机器人移动才能初始化"
    echo ""
    echo "  解决方法:"
    echo "    1. 控制机器人旋转 360 度:"
    echo "       rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0}, angular: {z: 0.3}}'"
    echo "       # 等待 20 秒后按 Ctrl+C 停止"
    echo ""
    echo "    2. 或者运行初始化脚本:"
    echo "       ./scripts/check_slam_init.sh"
    echo ""
    exit 1
}
echo ""

echo "[2.3] 检查点云发布..."
check_topic "/ydm/static_cloud_cam" "静态点云"
check_topic "/ydm/dynamic_cloud_cam" "动态点云"
echo ""

echo "=========================================="
echo " 层级3: OctoMap 建图"
echo "=========================================="
echo ""

echo "[3.1] 检查 OctoMap 节点..."
if rosnode list | grep -q "octomap_server"; then
    echo -e "  ${GREEN}✅${NC} OctoMap 节点运行中"
else
    echo -e "  ${RED}❌${NC} OctoMap 节点未运行"
    exit 1
fi
echo ""

echo "[3.2] 检查 VoxelGrid 预过滤..."
if rosnode list | grep -q "voxel_filter"; then
    echo -e "  ${GREEN}✅${NC} VoxelGrid 过滤器运行中"
    check_topic "/ydm/static_cloud_filtered" "过滤后点云" || echo ""
else
    echo -e "  ${YELLOW}⚠️${NC}  VoxelGrid 过滤器未运行 (可能未启用)"
fi
echo ""

echo "[3.3] 检查 OctoMap 输出..."
check_topic "/octomap_binary" "OctoMap 二进制" || {
    echo ""
    echo -e "  ${RED}问题: OctoMap 未生成地图${NC}"
    echo "  可能原因:"
    echo "    1. 点云输入不稳定"
    echo "    2. TF 链接断开 (map->camera)"
    echo ""
}
check_topic "/projected_map" "2D 投影地图" || {
    echo ""
    echo -e "  ${RED}问题: OctoMap 未发布 2D 地图${NC}"
    echo "  这会导致 costmap 为空"
    echo ""
    exit 1
}
echo ""

echo "=========================================="
echo " 层级4: Costmap 生成"
echo "=========================================="
echo ""

echo "[4.1] 检查 costmap relay..."
if rosnode list | grep -q "projected_map_to_global_costmap"; then
    echo -e "  ${GREEN}✅${NC} Costmap relay 运行中"
else
    echo -e "  ${RED}❌${NC} Costmap relay 未运行"
fi
echo ""

echo "[4.2] 检查 costmap 话题..."
check_topic "/ydm/global_costmap_inflated" "全局 costmap" || {
    echo ""
    echo -e "  ${RED}问题: Costmap 中继未工作${NC}"
    echo "  检查 octomap_from_ydm.launch 中的 relay 配置"
    echo ""
    exit 1
}
check_topic "/ydm/local_costmap_inflated" "局部 costmap"
echo ""

echo "=========================================="
echo " 层级5: TF 变换树"
echo "=========================================="
echo ""

echo "[5.1] 检查 TF 链接..."
if timeout 2 rosrun tf tf_echo map odom 2>/dev/null | grep -q "Translation"; then
    echo -e "  ${GREEN}✅${NC} map -> odom TF 正常"
else
    echo -e "  ${RED}❌${NC} map -> odom TF 断开"
    echo "     检查 map_odom_tf_bridge 节点是否运行"
fi

if timeout 2 rosrun tf tf_echo odom base_footprint 2>/dev/null | grep -q "Translation"; then
    echo -e "  ${GREEN}✅${NC} odom -> base_footprint TF 正常"
else
    echo -e "  ${RED}❌${NC} odom -> base_footprint TF 断开"
    echo "     检查 Gazebo 是否发布 /odom"
fi

if timeout 2 rosrun tf tf_echo map camera_link 2>/dev/null | grep -q "Translation"; then
    echo -e "  ${GREEN}✅${NC} map -> camera_link TF 正常"
else
    echo -e "  ${YELLOW}⚠️${NC}  map -> camera_link TF 断开"
    echo "     SLAM 可能未完全初始化"
fi
echo ""

echo "=========================================="
echo " 层级6: Frontier 探索"
echo "=========================================="
echo ""

echo "[6.1] 检查 frontier 检测..."
check_topic "/ydm/frontiers" "Frontier 点" || {
    echo ""
    echo -e "  ${RED}问题: Frontier 未检测到${NC}"
    echo "  原因: costmap 为空或全部已探索"
}

echo ""
echo "[6.2] 检查目标选择..."
if timeout 2 rostopic echo /ydm/frontier_explorer/selected_cluster_id -n 1 2>/dev/null | grep -q "data:"; then
    selected_id=$(timeout 2 rostopic echo /ydm/frontier_explorer/selected_cluster_id -n 1 2>/dev/null | grep "data:" | awk '{print $2}')
    if [ "$selected_id" = "-1" ]; then
        echo -e "  ${YELLOW}⚠️${NC}  没有目标被选中 (ID=-1)"
        echo "     frontier 存在但无法通过验证"
        echo "     尝试放宽参数: lethal_th, dyn_block_th"
    else
        echo -e "  ${GREEN}✅${NC} 目标已选中: cluster $selected_id"
    fi
else
    echo -e "  ${RED}❌${NC} 无法读取 selected_cluster_id"
fi
echo ""

echo "=========================================="
echo " 层级7: 导航执行"
echo "=========================================="
echo ""

echo "[7.1] 检查 move_base_flex..."
if rosnode list | grep -q "move_base_flex"; then
    echo -e "  ${GREEN}✅${NC} move_base_flex 运行中"
else
    echo -e "  ${RED}❌${NC} move_base_flex 未运行"
    exit 1
fi
echo ""

echo "[7.2] 检查导航目标..."
if timeout 2 rostopic echo /move_base_flex/current_goal -n 1 2>/dev/null | grep -q "pose:"; then
    echo -e "  ${GREEN}✅${NC} 有当前导航目标"
else
    echo -e "  ${RED}❌${NC} 没有导航目标"
    echo "     探索器未发送目标给 move_base_flex"
fi
echo ""

echo "[7.3] 检查速度输出..."
cmd_vel=$(timeout 2 rostopic echo /cmd_vel -n 1 2>/dev/null || echo "")
if [ -n "$cmd_vel" ]; then
    linear_x=$(echo "$cmd_vel" | grep -A3 "linear:" | grep "x:" | awk '{print $2}')
    angular_z=$(echo "$cmd_vel" | grep -A3 "angular:" | grep "z:" | awk '{print $2}')
    
    if [ "$linear_x" != "0.0" ] || [ "$angular_z" != "0.0" ]; then
        echo -e "  ${GREEN}✅${NC} 机器人正在移动"
        echo "     linear.x: $linear_x, angular.z: $angular_z"
    else
        echo -e "  ${YELLOW}⚠️${NC}  机器人静止 (速度为零)"
    fi
else
    echo -e "  ${RED}❌${NC} 无速度指令"
fi
echo ""

echo "=========================================="
echo " 诊断总结"
echo "=========================================="
echo ""
echo "根据诊断结果，问题可能在:"
echo ""
echo "  1. ❌ Gazebo 未运行或暂停 → 启动/恢复 Gazebo"
echo "  2. ❌ SLAM 未初始化 → 控制机器人旋转 360°"
echo "  3. ❌ OctoMap 无输出 → 检查 SLAM 点云和 TF"
echo "  4. ❌ Costmap 未中继 → 检查 relay 节点"
echo "  5. ❌ TF 链接断开 → 检查 tf_bridge 节点"
echo "  6. ⚠️  Frontier 无效 → 放宽探索参数"
echo "  7. ⚠️  导航无目标 → 检查探索器日志"
echo ""
