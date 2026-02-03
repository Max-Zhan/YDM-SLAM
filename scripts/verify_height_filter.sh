#!/usr/bin/env bash
# 高度过滤效果验证脚本
# 用途: 在 RViz 中可视化当前的高度过滤设置

set -euo pipefail

echo "╔════════════════════════════════════════════════════════════╗"
echo "║         高度过滤可视化验证工具                             ║"
echo "╚════════════════════════════════════════════════════════════╝"
echo ""

# 检查 ROS 是否运行
if ! rostopic list &>/dev/null; then
    echo "❌ ROS 未运行，请先启动系统"
    echo "   终端1: ./launch_small_house.sh"
    echo "   终端2: ./run_gazebo_turtlebot.sh"
    exit 1
fi

echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "📊 当前高度过滤参数"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

# 读取当前参数
OCTOMAP_MIN=$(rosparam get /octomap_server/pointcloud_min_z 2>/dev/null || echo "N/A")
OCTOMAP_MAX=$(rosparam get /octomap_server/pointcloud_max_z 2>/dev/null || echo "N/A")
OBSTACLE_MIN=$(rosparam get /dynprob_grid_mapper/obstacle_min_z 2>/dev/null || echo "N/A")
OBSTACLE_MAX=$(rosparam get /dynprob_grid_mapper/obstacle_max_z 2>/dev/null || echo "N/A")

echo "OctoMap (3D 可视化):"
echo "  最小高度: $OCTOMAP_MIN m"
echo "  最大高度: $OCTOMAP_MAX m"
echo ""
echo "2D Costmap (路径规划):"
echo "  最小高度: $OBSTACLE_MIN m"
echo "  最大高度: $OBSTACLE_MAX m"
echo ""

echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "🔍 验证步骤"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "1️⃣  查看点云高度分层:"
echo "   rostopic echo /ydm/static_cloud_cam | grep -A3 'height'"
echo ""
echo "2️⃣  在 RViz 中可视化点云:"
echo "   - 添加 PointCloud2 显示"
echo "   - Topic: /ydm/static_cloud_cam"
echo "   - Color Transformer: Z Axis"
echo "   - 观察哪些高度的点被保留"
echo ""
echo "3️⃣  查看 Costmap 效果:"
echo "   - 添加 Map 显示"
echo "   - Topic: /ydm/global_costmap_inflated"
echo "   - 检查障碍物识别是否正确"
echo ""
echo "4️⃣  验证桌下通行能力:"
echo "   如果环境中有桌子 (高度 ~0.70m):"
echo "   - 当前 OBSTACLE_MAX_Z = $OBSTACLE_MAX m"
if [ "$OBSTACLE_MAX" != "N/A" ]; then
    if (( $(echo "$OBSTACLE_MAX < 0.70" | bc -l) )); then
        echo "   ✅ 能从桌下通过 (0.40m < 0.70m)"
    else
        echo "   ❌ 无法从桌下通过 (${OBSTACLE_MAX}m >= 0.70m)"
    fi
fi
echo ""

echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "🛠️  调整建议"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

# TurtleBot3 高度检查
echo "TurtleBot3 Burger 参考尺寸:"
echo "  机器人底盘高度: ~0.01m"
echo "  机器人顶部高度: ~0.19m"
echo "  相机高度: ~0.30m"
echo "  总高度: ~0.31m"
echo ""

if [ "$OBSTACLE_MAX" != "N/A" ]; then
    echo "当前 OBSTACLE_MAX_Z = $OBSTACLE_MAX m"
    
    if (( $(echo "$OBSTACLE_MAX > 0.50" | bc -l) )); then
        echo "⚠️  警告: 设置过高，可能将桌面/高处物体误判为障碍"
        echo "   建议: export OBSTACLE_MAX_Z=0.40"
    elif (( $(echo "$OBSTACLE_MAX < 0.30" | bc -l) )); then
        echo "⚠️  警告: 设置过低，可能漏检高处障碍物"
        echo "   建议: export OBSTACLE_MAX_Z=0.40"
    else
        echo "✅ 设置合理"
    fi
fi
echo ""

echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "🔄 快速调整命令"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "如需调整参数，运行以下命令后重启节点:"
echo ""
echo "# 设置新参数"
echo "export OBSTACLE_MIN_Z=0.03"
echo "export OBSTACLE_MAX_Z=0.40"
echo ""
echo "# 重启 Costmap 节点"
echo "rosnode kill /dynprob_grid_mapper"
echo "roslaunch ydm_octomap_bridge grid_mapping.launch \\"
echo "  obstacle_min_z:=0.03 obstacle_max_z:=0.40 &"
echo ""

echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "📖 详细文档"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "cat config/turtlebot3_height_config.sh"
echo "cat config/HEIGHT_FILTER_GUIDE.md"
echo ""
