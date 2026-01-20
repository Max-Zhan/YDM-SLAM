#!/usr/bin/env bash
# 快速测试不同坐标系转换模式的脚本

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "======================================"
echo "坐标系转换快速测试工具"
echo "======================================"
echo ""
echo "此脚本将帮助您找到正确的坐标系转换模式"
echo ""

if [ $# -eq 0 ]; then
    echo "可用模式:"
    echo "  1) IDENTITY       - 不转换（ORB坐标系）"
    echo "  2) FLIP_Z         - 仅翻转Z轴 (z_ros = +y_orb)"
    echo "  3) NO_FLIP_Y      - 不翻转Y轴"
    echo "  4) CAMERA_OPTICAL - 标准转换（默认）"
    echo ""
    echo "用法: $0 <模式编号>"
    echo "示例: $0 2    # 测试FLIP_Z模式"
    echo ""
    echo "在RViz中检查点云方向："
    echo "  - Z轴应该向上（垂直）"
    echo "  - X轴应该向前（相机前进方向）"
    echo "  - Y轴应该向左"
    exit 0
fi

MODE_NUM=$1

case $MODE_NUM in
    1)
        MODE=IDENTITY
        echo "✓ 测试模式: IDENTITY (无旋转)"
        echo "  ORB: x_right, y_down, z_forward"
        echo "  → ROS: x_right, y_down, z_forward"
        ;;
    2)
        MODE=FLIP_Z
        echo "✓ 测试模式: FLIP_Z"
        echo "  ORB: x_right, y_down, z_forward"
        echo "  → ROS: z_forward, -x_left, +y_up"
        ;;
    3)
        MODE=NO_FLIP_Y
        echo "✓ 测试模式: NO_FLIP_Y"
        echo "  ORB: x_right, y_down, z_forward"
        echo "  → ROS: z_forward, -x_left, y_down"
        ;;
    4)
        MODE=CAMERA_OPTICAL
        echo "✓ 测试模式: CAMERA_OPTICAL (默认)"
        echo "  ORB: x_right, y_down, z_forward"
        echo "  → ROS: z_forward, -x_left, -y_up"
        ;;
    *)
        echo "❌ 错误: 无效的模式编号 $MODE_NUM"
        exit 1
        ;;
esac

echo ""
echo "设置环境变量..."
export YDM_ROS_TRANSFORM_MODE=$MODE

echo "启动SLAM..."
echo "在RViz中打开并订阅:"
echo "  - /ydm/static_cloud (PointCloud2)"
echo "  - /ydm/dynamic_cloud (PointCloud2)"
echo "  - /ydm/camera_pose (PoseStamped)"
echo ""
echo "检查点云是否正确对齐，按Ctrl+C停止"
echo ""

./run_dynamic.sh
