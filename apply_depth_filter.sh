#!/usr/bin/env bash
# 应用深度过滤设置并重新编译

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "===================================="
echo "应用深度过滤设置"
echo "===================================="
echo ""
echo "深度范围: 0.1m - 5.0m"
echo ""
echo "已修改的组件:"
echo "  ✅ OctoMap: max_range = 5.0m"
echo "  ✅ PointCloudMapping: minDepth = 0.1m, maxDepth = 5.0m"
echo "  ✅ Tracking (动态检测): kDepthMin = 0.1m, kDepthMax = 5.0m"
echo "  ✅ 启动脚本: YDM_PCD_MIN_DEPTH = 0.1, YDM_PCD_MAX_DEPTH = 5.0"
echo ""
echo "说明:"
echo "  • 匹配 RealSense D435 相机规格 (URDF 中设置为 0.1m - 5.0m)"
echo "  • 过滤掉超出范围的深度数据"
echo "  • 减少噪声和无效点云"
echo ""

# 1. 重新编译核心 SLAM 系统
echo "[1/2] 重新编译 SLAM 系统..."
if [ -d "build" ]; then
    echo "  清理旧的编译文件..."
    rm -rf build
fi

echo "  编译中..."
if ./build.sh rgbd; then
    echo "  ✅ SLAM 系统编译成功"
else
    echo "  ❌ 编译失败，请检查错误信息"
    exit 1
fi
echo ""

# 2. 重新编译 ROS workspace (如果需要)
echo "[2/2] 检查 ROS workspace..."
if [ -f "ros_ws/devel/setup.bash" ]; then
    echo "  ℹ️  ROS workspace 已编译"
    echo "  ℹ️  OctoMap launch 文件修改不需要重新编译"
else
    echo "  编译 ROS workspace..."
    cd ros_ws
    catkin_make
    cd "$SCRIPT_DIR"
fi
echo ""

echo "===================================="
echo "编译完成！"
echo "===================================="
echo ""
echo "深度过滤设置已应用:"
echo ""
echo "1. 相机深度范围 (URDF):"
echo "   • 最小: 0.1m"
echo "   • 最大: 5.0m"
echo ""
echo "2. OctoMap 深度过滤:"
echo "   • max_range: 5.0m"
echo "   • 超过 5m 的点不会加入地图"
echo ""
echo "3. SLAM 点云生成:"
echo "   • minDepth: 0.1m"
echo "   • maxDepth: 5.0m"
echo "   • 可通过环境变量覆盖:"
echo "     YDM_PCD_MIN_DEPTH=0.1 YDM_PCD_MAX_DEPTH=5.0"
echo ""
echo "4. 动态检测深度范围:"
echo "   • kDepthMin: 0.1m"
echo "   • kDepthMax: 5.0m"
echo ""
echo "下一步:"
echo "  1. 重新启动系统:"
echo "     ./run_gazebo_turtlebot.sh"
echo ""
echo "  2. 观察效果:"
echo "     • 点云应该只包含 0.1m - 5.0m 范围内的点"
echo "     • OctoMap 不会有超过 5m 的障碍物"
echo "     • 减少远距离噪声"
echo ""
echo "调整深度范围 (可选):"
echo "  如果需要不同的深度范围，可以设置环境变量:"
echo "  YDM_PCD_MIN_DEPTH=0.2 YDM_PCD_MAX_DEPTH=8.0 ./run_gazebo_turtlebot.sh"
echo ""
