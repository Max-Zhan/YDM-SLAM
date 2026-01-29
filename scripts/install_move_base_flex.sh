#!/usr/bin/env bash
# 安装和测试 move_base_flex

set -e

echo "===================================="
echo "move_base_flex 安装和测试"
echo "===================================="
echo ""

# 1. 检查是否已安装
echo "[1] 检查 move_base_flex 安装状态..."
if rospack find mbf_costmap_nav &>/dev/null; then
    echo "  ✅ move_base_flex 已安装"
    MBF_VERSION=$(rosversion mbf_costmap_nav 2>/dev/null || echo "unknown")
    echo "     版本: $MBF_VERSION"
else
    echo "  ❌ move_base_flex 未安装"
    echo ""
    echo "正在安装 move_base_flex..."
    sudo apt-get update
    sudo apt-get install -y ros-${ROS_DISTRO:-noetic}-move-base-flex

    if rospack find mbf_costmap_nav &>/dev/null; then
        echo "  ✅ 安装成功"
    else
        echo "  ❌ 安装失败"
        exit 1
    fi
fi
echo ""

# 2. 检查配置文件
echo "[2] 检查配置文件..."
CONFIG_DIR="ros_ws/src/ydm_move_base_demo/config"
LAUNCH_DIR="ros_ws/src/ydm_move_base_demo/launch"

FILES=(
    "$CONFIG_DIR/mbf_costmap_nav_params.yaml"
    "$CONFIG_DIR/mbf_planners.yaml"
    "$CONFIG_DIR/mbf_recovery_behaviors.yaml"
    "$LAUNCH_DIR/move_base_flex_ydm.launch"
)

ALL_EXIST=true
for file in "${FILES[@]}"; do
    if [ -f "$file" ]; then
        echo "  ✅ $file"
    else
        echo "  ❌ $file (缺失)"
        ALL_EXIST=false
    fi
done

if [ "$ALL_EXIST" = false ]; then
    echo ""
    echo "  ⚠️  部分配置文件缺失"
    echo "     请确保所有配置文件已创建"
    exit 1
fi
echo ""

# 3. 检查主启动文件
echo "[3] 检查主启动文件更新..."
if grep -q "use_move_base_flex" ros_ws/src/ydm_octomap_bridge/launch/ydm_all_in_one.launch; then
    echo "  ✅ ydm_all_in_one.launch 已更新"
else
    echo "  ❌ ydm_all_in_one.launch 未更新"
    echo "     需要添加 use_move_base_flex 参数"
    exit 1
fi
echo ""

# 4. 编译 ROS 工作空间
echo "[4] 编译 ROS 工作空间..."
cd ros_ws
if catkin_make; then
    echo "  ✅ 编译成功"
else
    echo "  ❌ 编译失败"
    exit 1
fi
cd ..
echo ""

# 5. 测试配置
echo "[5] 测试配置..."
source ros_ws/devel/setup.bash

# 检查 launch 文件语法
if roslaunch --files ydm_move_base_demo move_base_flex_ydm.launch &>/dev/null; then
    echo "  ✅ launch 文件语法正确"
else
    echo "  ❌ launch 文件语法错误"
    exit 1
fi
echo ""

echo "===================================="
echo "安装完成！"
echo "===================================="
echo ""
echo "使用方法:"
echo ""
echo "1. 使用 move_base_flex 启动:"
echo "   ./run_gazebo_turtlebot.sh"
echo "   # 然后在另一个终端:"
echo "   roslaunch ydm_octomap_bridge ydm_all_in_one.launch use_move_base_flex:=true"
echo ""
echo "2. 或者修改 run_gazebo_turtlebot.sh 添加:"
echo "   USE_MOVE_BASE_FLEX=1"
echo ""
echo "3. 验证 move_base_flex 运行:"
echo "   rosnode list | grep move_base_flex"
echo "   rostopic list | grep move_base_flex"
echo ""
echo "4. 查看状态:"
echo "   rostopic echo /move_base_flex/status"
echo ""
echo "5. 切换规划器:"
echo "   rosservice call /move_base_flex/set_planner \"planner: 'Navfn'\""
echo ""
echo "详细文档: MOVE_BASE_FLEX_MIGRATION.md"
echo ""
