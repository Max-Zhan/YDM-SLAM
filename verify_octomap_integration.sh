#!/bin/bash
# YDM-SLAM OctoMap/Costmap 集成 - 快速验证脚本

echo "========================================"
echo "YDM-SLAM 动态概率集成验证"
echo "========================================"
echo ""

# 步骤1：检查编译
echo "步骤 1/5: 检查编译状态..."
if [ ! -f "./lib/libORB_SLAM3.so" ]; then
    echo "❌ 未找到编译产物，正在编译..."
    ./build.sh rgbd || { echo "编译失败"; exit 1; }
else
    echo "✅ 编译产物存在"
fi
echo ""

# 步骤2：检查配置文件
echo "步骤 2/5: 检查ROS配置文件..."
files=(
    "ros_ws/OCTOMAP_COSTMAP_INTEGRATION.md"
    "ros_ws/octomap_server.launch"
    "ros_ws/costmap_common_params.yaml"
    "ros_ws/dynprob_filter.py"
    "ros_ws/verify_dynprob_encoding.py"
)

missing=0
for f in "${files[@]}"; do
    if [ ! -f "$f" ]; then
        echo "❌ 缺失: $f"
        missing=$((missing+1))
    fi
done

if [ $missing -eq 0 ]; then
    echo "✅ 所有配置文件就绪 (${#files[@]} 个)"
else
    echo "❌ 缺失 $missing 个文件"
    exit 1
fi
echo ""

# 步骤3：检查run_dynamic.sh配置
echo "步骤 3/5: 检查 run_dynamic.sh 配置..."
if grep -q "YDM_ROS=1" run_dynamic.sh; then
    echo "✅ YDM_ROS=1 已配置"
else
    echo "⚠️  YDM_ROS未设置，点云不会发布到ROS"
fi

if grep -q "YDM_OBS_STRIDE=2" run_dynamic.sh; then
    echo "✅ YDM_OBS_STRIDE=2 (减少观测滞后)"
elif grep -q "YDM_OBS_STRIDE=3" run_dynamic.sh; then
    echo "⚠️  YDM_OBS_STRIDE=3 (可能有滞后，建议改为2)"
fi

if grep -q "YDM_OBS_WARMUP_FRAMES=[1-9]" run_dynamic.sh; then
    echo "✅ YDM_OBS_WARMUP_FRAMES 已配置"
else
    echo "⚠️  YDM_OBS_WARMUP_FRAMES未设置"
fi

if grep -q "YDM_REFINE_DILATE=7" run_dynamic.sh; then
    echo "✅ YDM_REFINE_DILATE=7 (大膨胀核，减少边缘泄露)"
elif grep -q "YDM_REFINE_DILATE=5" run_dynamic.sh; then
    echo "ℹ️  YDM_REFINE_DILATE=5 (标准配置)"
fi
echo ""

# 步骤4：检查ROS环境
echo "步骤 4/5: 检查ROS环境..."
if command -v roscore &> /dev/null; then
    echo "✅ ROS已安装"
    
    if pgrep -x "roscore" > /dev/null; then
        echo "✅ roscore 正在运行"
        
        # 检查YDM-SLAM是否在运行
        if rostopic list 2>/dev/null | grep -q "ydm"; then
            echo "✅ YDM-SLAM 话题已发布"
            echo ""
            echo "当前可用的YDM话题:"
            rostopic list 2>/dev/null | grep ydm | sed 's/^/  /'
        else
            echo "⚠️  未检测到YDM-SLAM话题"
            echo "请在另一终端运行: ./run_dynamic.sh"
        fi
    else
        echo "⚠️  roscore 未运行"
        echo "请先运行: roscore"
    fi
else
    echo "⚠️  未找到ROS"
    echo "请先安装ROS或source环境:"
    echo "  source /opt/ros/noetic/setup.bash"
fi
echo ""

# 步骤5：显示启动指南
echo "步骤 5/5: 启动指南"
echo "========================================"
echo ""
echo "🚀 方案A: 仅OctoMap（最简单）"
echo "---"
echo "Terminal 1:"
echo "  cd ~/DynamicSLAM/YOLOv8-ORBSLAM"
echo "  ./run_dynamic.sh"
echo ""
echo "Terminal 2:"
echo "  roslaunch ros_ws/octomap_server.launch"
echo ""
echo "Terminal 3:"
echo "  rosrun rviz rviz"
echo "  # 添加: MarkerArray → /ydm/octomap_occupied"
echo ""
echo "---"
echo "🚀 方案B: 验证动态概率编码"
echo "---"
echo "Terminal 1:"
echo "  ./run_dynamic.sh"
echo ""
echo "Terminal 2:"
echo "  rosrun ydm_slam_ros verify_dynprob_encoding.py"
echo "  # 或直接运行: ./ros_ws/verify_dynprob_encoding.py"
echo ""
echo "---"
echo "🚀 方案C: 完整导航栈（OctoMap + Costmap + Move Base）"
echo "---"
echo "Terminal 1:"
echo "  ./run_dynamic.sh"
echo ""
echo "Terminal 2:"
echo "  roslaunch ros_ws/full_navigation.launch \\"
echo "    enable_octomap:=true \\"
echo "    enable_move_base:=true"
echo ""
echo "========================================"
echo ""
echo "📚 详细文档:"
echo "  - ros_ws/OCTOMAP_COSTMAP_INTEGRATION.md (完整指南)"
echo "  - ros_ws/README.md (快速开始)"
echo "  - OCTOMAP_INTEGRATION_SUMMARY.md (实现总结)"
echo ""
echo "✅ 验证完成！"
