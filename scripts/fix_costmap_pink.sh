#!/bin/bash
# 修复local costmap粉色和红色问题的快速脚本

echo "=== 修复Local Costmap问题 ==="
echo ""

echo "【问题诊断】"
echo "✅ RGB相机发布: ~26 Hz"
echo "✅ 深度相机发布: ~26 Hz"
echo "✅ SLAM位姿发布: 10 Hz"
echo "❌ 点云发布: ~0.1 Hz (仅在关键帧时)"
echo "❌ 观测持久化: 0.0秒 (数据立即过期)"
echo ""

echo "【根本原因】"
echo "YDM-SLAM的点云只在创建关键帧时发布（机器人移动时）"
echo "当机器人静止时，没有新点云数据，costmap变为'未知'（粉色）"
echo "observation_persistence=0.0 导致数据不保留"
echo ""

echo "【解决方案】"
echo "已修改配置文件，增加observation_persistence到10秒"
echo "需要重启move_base_flex以应用更改"
echo ""

# 检查ROS是否运行
if ! pgrep -x "roscore" > /dev/null && ! pgrep -x "rosmaster" > /dev/null; then
    echo "❌ ROS未运行"
    exit 1
fi

echo "步骤1: 检查当前配置..."
echo "当前observation_persistence:"
rosparam get /move_base_flex/local_costmap/voxel_layer/static_cloud/observation_persistence 2>/dev/null || echo "  无法读取"
echo ""

echo "步骤2: 动态设置参数（临时修复）..."
rosparam set /move_base_flex/local_costmap/voxel_layer/static_cloud/observation_persistence 10.0
rosparam set /move_base_flex/local_costmap/voxel_layer/free_cloud/observation_persistence 10.0
echo "✅ 参数已设置"
echo ""

echo "步骤3: 清除costmap..."
rosservice call /move_base_flex/clear_costmaps "{}" 2>/dev/null && echo "✅ Costmap已清除" || echo "⚠️  清除失败"
echo ""

echo "步骤4: 验证配置..."
echo "新的observation_persistence:"
rosparam get /move_base_flex/local_costmap/voxel_layer/static_cloud/observation_persistence 2>/dev/null
echo ""

echo "=== 修复完成 ==="
echo ""
echo "【注意】"
echo "1. 动态参数修改是临时的，重启后会失效"
echo "2. 配置文件已永久修改: config/costmap_common.yaml"
echo "3. 要永久生效，需要重启整个系统"
echo ""
echo "【验证方法】"
echo "1. 在RViz中查看 /move_base_flex/local_costmap/costmap"
echo "2. 移动机器人触发关键帧创建"
echo "3. 观察costmap是否从粉色变为正常（蓝色/灰色）"
echo "4. 停止机器人，观察costmap是否保持10秒"
echo ""
echo "【如果仍有红色区域】"
echo "可能是机器人看到自身，尝试:"
echo "  export YDM_PCD_MIN_DEPTH=0.3  # 增加最小深度过滤"
echo "  然后重启YDM-SLAM"
