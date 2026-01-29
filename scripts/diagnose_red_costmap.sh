#!/bin/bash
# 诊断机器人脚下costmap为红色的问题

echo "=== 机器人脚下红色Costmap诊断 ==="
echo ""

# 检查ROS是否运行
if ! pgrep -x "roscore" > /dev/null && ! pgrep -x "rosmaster" > /dev/null; then
    echo "❌ ROS未运行，请先启动系统"
    exit 1
fi

echo "【问题】机器人脚下costmap显示红色（致命障碍物）"
echo "【影响】局部规划器无法生成有效轨迹，导致 'Controller failed' 错误"
echo ""

echo "=== 1. 检查点云数据源 ==="
echo "---"
echo "检查YDM点云是否在发布..."
if timeout 2 rostopic hz /ydm/static_cloud_cam 2>&1 | grep -q "average rate"; then
    echo "✅ 静态点云正在发布"
    rostopic hz /ydm/static_cloud_cam 2>&1 | head -3
else
    echo "❌ 静态点云未发布或频率过低"
fi
echo ""

echo "=== 2. 检查点云高度分布 ==="
echo "---"
echo "采样点云数据，分析Z坐标分布..."
timeout 3 rostopic echo /ydm/static_cloud_cam -n 1 2>&1 | \
    grep -A 1 "z:" | grep -oP "(?<=z: )[0-9.-]+" | \
    awk '{
        if (NR==1) {min=$1; max=$1}
        if ($1 < min) min=$1
        if ($1 > max) max=$1
        sum+=$1; count++
    } END {
        if (count > 0) {
            printf "  点云Z范围: %.3f ~ %.3f 米\n", min, max
            printf "  平均高度: %.3f 米\n", sum/count
            if (min < 0.05) {
                printf "  ⚠️  警告: 检测到低于0.05m的点（可能是地面）\n"
            }
            if (min < -0.1) {
                printf "  ⚠️  警告: 检测到负Z值点（坐标系可能有问题）\n"
            }
        } else {
            print "  ❌ 无法解析点云数据"
        }
    }'
echo ""

echo "=== 3. 检查OctoMap高度过滤配置 ==="
echo "---"
echo "pointcloud_min_z: $(rosparam get /octomap_server/pointcloud_min_z 2>/dev/null || echo '未设置')"
echo "pointcloud_max_z: $(rosparam get /octomap_server/pointcloud_max_z 2>/dev/null || echo '未设置')"
echo ""
echo "建议值:"
echo "  pointcloud_min_z: 0.05  (过滤地面)"
echo "  pointcloud_max_z: 2.0   (过滤天花板)"
echo ""

echo "=== 4. 检查深度过滤配置 ==="
echo "---"
echo "YDM_PCD_MIN_DEPTH: ${YDM_PCD_MIN_DEPTH:-未设置}"
echo "YDM_PCD_MAX_DEPTH: ${YDM_PCD_MAX_DEPTH:-未设置}"
echo ""
echo "建议值:"
echo "  YDM_PCD_MIN_DEPTH=0.1  (过滤相机近处)"
echo "  YDM_PCD_MAX_DEPTH=4.8  (匹配传感器范围)"
echo ""

echo "=== 5. 检查机器人Footprint配置 ==="
echo "---"
if rosparam get /move_base_flex/global_costmap/footprint 2>/dev/null; then
    echo "Global costmap footprint:"
    rosparam get /move_base_flex/global_costmap/footprint
elif rosparam get /move_base/global_costmap/footprint 2>/dev/null; then
    echo "Global costmap footprint:"
    rosparam get /move_base/global_costmap/footprint
else
    echo "⚠️  未找到footprint配置"
fi
echo ""

echo "TurtleBot3 Burger标准footprint:"
echo "  [[0.11, 0.08], [0.11, -0.08], [-0.11, -0.08], [-0.11, 0.08]]"
echo "  (约22cm x 16cm)"
echo ""

echo "=== 6. 检查TF变换（相机位置）==="
echo "---"
echo "检查base_footprint到相机的变换..."
timeout 2 rosrun tf tf_echo base_footprint rgbd_camera_color_optical_frame 2>&1 | head -n 15 || \
timeout 2 rosrun tf tf_echo base_footprint camera_link 2>&1 | head -n 15 || \
echo "⚠️  无法获取TF变换"
echo ""

echo "=== 7. 可视化检查建议 ==="
echo "---"
echo "在RViz中添加以下显示项进行可视化诊断:"
echo ""
echo "1. PointCloud2 - /ydm/static_cloud_cam"
echo "   • 设置Color Transformer为 'AxisColor'"
echo "   • 设置Axis为 'Z'"
echo "   • 检查是否有红色点（低Z值）在机器人脚下"
echo ""
echo "2. Map - /move_base_flex/local_costmap/costmap 或 /move_base/local_costmap/costmap"
echo "   • 红色区域 = 致命障碍物 (cost 254-255)"
echo "   • 蓝色区域 = 自由空间 (cost 0)"
echo "   • 检查机器人中心是否被红色覆盖"
echo ""
echo "3. TF - 显示所有坐标系"
echo "   • 检查相机位置是否合理（应在机器人上方）"
echo "   • 检查相机朝向（Z轴应朝前）"
echo ""

echo "=== 8. 常见原因与解决方案 ==="
echo "---"
echo ""
echo "【原因1】相机看到机器人自身"
echo "  症状: 点云中有固定的障碍物跟随机器人移动"
echo "  解决: 需要实现self-filtering（当前未实现）"
echo "  临时方案:"
echo "    • 调整相机安装角度（向上倾斜5-10度）"
echo "    • 增加 YDM_PCD_MIN_DEPTH（如0.1→0.3）"
echo "    • 在URDF中调整相机位置"
echo ""
echo "【原因2】地面被检测为障碍物"
echo "  症状: 机器人周围一圈红色"
echo "  解决:"
echo "    • 确保OctoMap高度过滤启用: pointcloud_min_z=0.05"
echo "    • 检查相机高度: 应>0.2m"
echo "    • 检查TF变换: map坐标系Z轴应向上"
echo ""
echo "【原因3】坐标系转换错误"
echo "  症状: 点云位置不对，或上下颠倒"
echo "  解决:"
echo "    • 检查 YDM_ROS_TRANSFORM_MODE 设置"
echo "    • 尝试: YDM_ROS_TRANSFORM_MODE=CAMERA_OPTICAL"
echo "    • 或尝试: YDM_ROS_TRANSFORM_MODE=FLIP_Z"
echo ""
echo "【原因4】Inflation radius过大"
echo "  症状: 小障碍物被过度膨胀"
echo "  解决:"
echo "    • 检查 inflation_dist 参数（TEB: 0.30m）"
echo "    • 检查 min_obstacle_dist 参数（TEB: 0.20m）"
echo ""

echo "=== 9. 快速修复命令 ==="
echo "---"
echo "# 方案A: 增加深度过滤（过滤近处点）"
echo "export YDM_PCD_MIN_DEPTH=0.3  # 从0.1增加到0.3"
echo ""
echo "# 方案B: 调整OctoMap高度过滤"
echo "rosparam set /octomap_server/pointcloud_min_z 0.10  # 从0.05增加到0.10"
echo "rosservice call /octomap_server/reset  # 重置地图"
echo ""
echo "# 方案C: 检查并调整相机TF"
echo "rosrun tf view_frames  # 生成TF树图"
echo "evince frames.pdf      # 查看TF关系"
echo ""

echo "=== 诊断完成 ==="
echo ""
echo "下一步:"
echo "1. 在RViz中可视化点云，确认问题来源"
echo "2. 根据上述原因选择对应解决方案"
echo "3. 修改配置后重启系统测试"
