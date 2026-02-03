#!/usr/bin/env bash
# 方案5 参数改进说明和验证
# 
# 改进措施：
# 1. OctoMap 分辨率: 0.10 → 0.20 (更大体素，容忍小跳变)
# 2. VoxelGrid 预过滤: leaf_size=0.20 (与 OctoMap 分辨率一致)
# 3. Raycast range: 8.0m (减少远距离累积误差)
#
# 预期效果：
# - 位姿跳变时，更大体素可以吸收小幅错位
# - VoxelGrid 预过滤减少点云密度，避免重复插入
# - 较短 raycast 范围减少远处观测的累积漂移
#
# 使用方法：
#   ./verify_octomap_improvements.sh

set -euo pipefail

echo "========================================="
echo "方案5 - OctoMap 参数改进验证"
echo "========================================="
echo ""
echo "改进内容："
echo "  ✅ 分辨率: 0.10 → 0.20 (减少体素数量，提高容错)"
echo "  ✅ VoxelGrid 预过滤: leaf_size=0.20 (去除冗余点)"
echo "  ✅ Raycast range: 8.0m (减少远距离误差累积)"
echo ""
echo "验证步骤："
echo "  1. 启动系统后观察 /ydm/static_cloud_filtered 话题"
echo "  2. 检查 VoxelFilter 日志中的点云缩减率"
echo "  3. 运行后对比 OctoMap 清晰度和重影情况"
echo ""

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Source ROS
source /opt/ros/noetic/setup.bash
if [[ -f "$SCRIPT_DIR/ros_ws/devel/setup.bash" ]]; then
    source "$SCRIPT_DIR/ros_ws/devel/setup.bash"
fi

echo "========================================="
echo "检查 1: 确认 VoxelFilter 节点已编译"
echo "========================================="
if [[ -f "$SCRIPT_DIR/ros_ws/devel/lib/ydm_octomap_bridge/voxel_filter_node" ]]; then
    echo "  ✅ voxel_filter_node 可执行文件存在"
else
    echo "  ❌ voxel_filter_node 未找到，请先编译:"
    echo "     cd ros_ws && catkin_make --pkg ydm_octomap_bridge"
    exit 1
fi
echo ""

echo "========================================="
echo "检查 2: 查看 launch 文件配置"
echo "========================================="
echo "octomap_from_ydm.launch 关键参数:"
grep -E "(resolution|voxel_leaf_size|raycast_range|enable_voxel_filter)" \
    "$SCRIPT_DIR/ros_ws/src/ydm_octomap_bridge/launch/octomap_from_ydm.launch" | head -n 10
echo ""

echo "========================================="
echo "检查 3: run_gazebo_turtlebot.sh 配置"
echo "========================================="
echo "OctoMap 启动参数:"
grep -A 15 "启动 OctoMap Server" "$SCRIPT_DIR/run_gazebo_turtlebot.sh" | grep -E "(resolution|raycast_range|voxel)" | head -n 5
echo ""

echo "========================================="
echo "快速测试建议"
echo "========================================="
echo "1. 启动 Gazebo + YDM-SLAM:"
echo "   ./run_gazebo_turtlebot.sh"
echo ""
echo "2. 在另一个终端监控点云缩减效果:"
echo "   source ros_ws/devel/setup.bash"
echo "   rostopic echo /ydm/static_cloud_filtered/header --noarr"
echo "   # 观察 VoxelFilter 的 '点云缩减' 日志输出"
echo ""
echo "3. 在 RViz 中对比："
echo "   - 添加 PointCloud2 显示 /ydm/static_cloud_cam (原始点云)"
echo "   - 添加 PointCloud2 显示 /ydm/static_cloud_filtered (过滤后)"
echo "   - 添加 OccupancyGrid 显示 /projected_map"
echo "   - 观察地图清晰度和重影情况"
echo ""
echo "4. 关键指标："
echo "   - VoxelFilter 日志应显示 60-80% 点云缩减率"
echo "   - OctoMap 体素数量应比之前少 (8倍差异: 0.2³ vs 0.1³)"
echo "   - 位姿跳变后重影应减少"
echo ""

echo "========================================="
echo "高级调试"
echo "========================================="
echo "如果效果不理想，可尝试："
echo ""
echo "1. 进一步增大分辨率 (牺牲细节换取稳定性):"
echo "   修改 octomap_from_ydm.launch:"
echo "   resolution:=0.25"
echo "   voxel_leaf_size:=0.25"
echo ""
echo "2. 缩短 raycast_range (减少误差传播):"
echo "   raycast_range:=5.0"
echo ""
echo "3. 调整 sensor model (更保守的更新策略):"
echo "   prob_hit:=0.60"
echo "   prob_miss:=0.45"
echo ""
echo "4. 如果仍然混乱，考虑方案4（SLAM状态过滤）"
echo "   只在 Tracking::OK 状态插入点云"
echo ""

echo "验证脚本完成"
