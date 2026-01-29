#!/usr/bin/env bash
# 快速诊断costmap更新延迟问题

echo "=== Costmap更新延迟诊断 ==="
echo ""

echo "1. 点云发布频率:"
timeout 3 rostopic hz /ydm/static_cloud_cam 2>&1 | grep "average rate" || echo "  ❌ 点云未发布或频率极低"

echo ""
echo "2. Costmap更新频率:"
echo "  Local: $(rosparam get /move_base_flex/local_costmap/update_frequency 2>/dev/null || echo 'N/A') Hz"
echo "  Global: $(rosparam get /move_base_flex/global_costmap/update_frequency 2>/dev/null || echo 'N/A') Hz"

echo ""
echo "3. 障碍物检测范围:"
echo "  obstacle_range: $(rosparam get /move_base_flex/local_costmap/voxel_layer/static_cloud/obstacle_range 2>/dev/null || echo 'N/A') m"
echo "  raytrace_range: $(rosparam get /move_base_flex/local_costmap/voxel_layer/static_cloud/raytrace_range 2>/dev/null || echo 'N/A') m"

echo ""
echo "4. 机器人速度:"
echo "  max_vel_x: $(rosparam get /move_base_flex/TEB/max_vel_x 2>/dev/null || rosparam get /move_base_flex/TrajectoryPlanner/max_vel_x 2>/dev/null || echo 'N/A') m/s"

echo ""
echo "5. 观测持久化:"
echo "  observation_persistence: $(rosparam get /move_base_flex/local_costmap/voxel_layer/static_cloud/observation_persistence 2>/dev/null || echo 'N/A') s"

echo ""
echo "=== 问题分析 ==="
echo "如果点云频率 < 1 Hz，costmap无法及时更新"
echo "如果 obstacle_range < 2m，检测距离太近"
echo "如果 max_vel_x > 0.2 m/s 且点云慢，容易碰撞"
