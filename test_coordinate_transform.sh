#!/usr/bin/env bash
# 测试不同的坐标系转换模式
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "======================================"
echo "坐标系转换模式测试工具"
echo "======================================"
echo ""
echo "可用模式："
echo "  1) IDENTITY       - 不转换（调试用）"
echo "  2) FLIP_Z         - 仅翻转Z轴"
echo "  3) NO_FLIP_Y      - 不翻转Y轴"
echo "  4) CAMERA_OPTICAL - 标准OpenCV→ROS转换（默认）"
echo ""

if [ $# -eq 0 ]; then
    echo "用法: $0 <模式编号>"
    echo "示例: $0 2    # 使用FLIP_Z模式"
    echo ""
    echo "或直接设置环境变量："
    echo "  export YDM_ROS_TRANSFORM_MODE=FLIP_Z"
    echo "  ./run_astra_slam.sh"
    exit 1
fi

MODE_NUM=$1

case $MODE_NUM in
    1)
        export YDM_ROS_TRANSFORM_MODE=IDENTITY
        echo "✓ 选择模式: IDENTITY (无旋转)"
        ;;
    2)
        export YDM_ROS_TRANSFORM_MODE=FLIP_Z
        echo "✓ 选择模式: FLIP_Z (z_ros = +y_orb)"
        ;;
    3)
        export YDM_ROS_TRANSFORM_MODE=NO_FLIP_Y
        echo "✓ 选择模式: NO_FLIP_Y"
        ;;
    4)
        export YDM_ROS_TRANSFORM_MODE=CAMERA_OPTICAL
        echo "✓ 选择模式: CAMERA_OPTICAL (默认)"
        ;;
    *)
        echo "错误: 无效的模式编号 $MODE_NUM"
        exit 1
        ;;
esac

echo ""
echo "启动SLAM系统..."
echo "在RViz中检查点云方向是否正确"
echo "按Ctrl+C停止"
echo ""

./run_astra_slam.sh
