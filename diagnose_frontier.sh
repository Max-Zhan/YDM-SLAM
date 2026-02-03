#!/bin/bash
# 前沿点检测问题诊断脚本

set -e

echo "=========================================="
echo " 前沿点检测诊断工具"
echo "=========================================="
echo ""

# 检查ROS节点是否运行
echo "[1/5] 检查ROS节点状态..."
if rosnode list | grep -q "ydm_frontier_explorer"; then
    echo "  ✓ ydm_frontier_explorer 节点正在运行"
else
    echo "  ✗ ydm_frontier_explorer 节点未运行"
    echo "     请先启动: ./scripts/run_ros.sh --with-slam"
    exit 1
fi
echo ""

# 检查话题
echo "[2/5] 检查话题发布状态..."
for topic in "/ydm/global_costmap_inflated" "/ydm/global_static" "/ydm/global_dyn"; do
    if rostopic list | grep -q "$topic"; then
        hz=$(timeout 2 rostopic hz $topic 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
        echo "  • $topic: $hz Hz"
    else
        echo "  ✗ $topic 未发布"
    fi
done
echo ""

# 查看探索器日志（最近30行）
echo "[3/5] 查看探索器最近日志..."
echo "----------------------------------------"
rosnode info /ydm_frontier_explorer 2>/dev/null | grep -A5 "Publications" || echo "无法获取节点信息"
echo "----------------------------------------"
echo ""

# 检查参数配置
echo "[4/5] 检查关键参数..."
echo "  • lambda_heading: $(rosparam get /ydm_frontier_explorer/lambda_heading 2>/dev/null || echo '默认60.0')"
echo "  • max_yaw_change: $(rosparam get /ydm_frontier_explorer/max_yaw_change 2>/dev/null || echo '默认1.047 (60度)')"
echo "  • lethal_th: $(rosparam get /ydm_frontier_explorer/lethal_th 2>/dev/null || echo '默认100')"
echo "  • free_th: $(rosparam get /ydm_frontier_explorer/free_th 2>/dev/null || echo '默认25')"
echo "  • min_cluster_cells: $(rosparam get /ydm_frontier_explorer/min_cluster_cells 2>/dev/null || echo '默认15')"
echo "  • r_min: $(rosparam get /ydm_frontier_explorer/r_min 2>/dev/null || echo '默认0.6')"
echo "  • r_max: $(rosparam get /ydm_frontier_explorer/r_max 2>/dev/null || echo '默认1.0')"
echo "  • dyn_block_th: $(rosparam get /ydm_frontier_explorer/dyn_block_th 2>/dev/null || echo '默认0.65')"
echo ""

# 实时监控（3秒）
echo "[5/5] 监控3秒实时输出..."
echo "----------------------------------------"
timeout 3 rostopic echo /ydm_frontier_explorer/selected_cluster_id 2>/dev/null || echo "没有目标被选中"
echo "----------------------------------------"
echo ""

echo "=========================================="
echo " 常见问题与解决方案"
echo "=========================================="
echo ""
echo "问题1: 没有前沿点 (frontiers=0)"
echo "  原因: 环境已完全探索或地图未初始化"
echo "  解决: 检查 /ydm/global_static 地图是否正常发布"
echo ""
echo "问题2: 前沿点存在但没有聚类 (clusters=0)"
echo "  原因: min_cluster_cells 太大"
echo "  解决: rosparam set /ydm_frontier_explorer/min_cluster_cells 8"
echo ""
echo "问题3: 有聚类但没有valid stance (no_valid_stance)"
echo "  原因: ComputeStance 过滤条件太严"
echo "  可能原因:"
echo "    - lethal_th 太低，导致膨胀costmap拒绝所有位置"
echo "    - dyn_block_th 太低，动态概率过滤掉所有位置"
echo "    - r_min/r_max 范围太窄"
echo "  解决:"
echo "    rosparam set /ydm_frontier_explorer/lethal_th 150  # 放宽障碍物阈值"
echo "    rosparam set /ydm_frontier_explorer/dyn_block_th 0.8  # 提高动态阈值"
echo "    rosparam set /ydm_frontier_explorer/r_max 2.5  # 扩大观测距离"
echo ""
echo "问题4: 有valid stance但规划失败 (plan_fail > 0)"
echo "  原因: RRT*/ThetaStar 无法找到无碰撞路径"
echo "  解决: 检查 costmap 膨胀半径，可能太大"
echo ""
echo "问题5: 规划成功但约束失败 (constraint_fail > 0)"
echo "  原因: 路径中未知空间太多"
echo "  解决: rosparam set /ydm_frontier_explorer/unknown_ratio_max 0.5  # 放宽未知比例"
echo ""
echo "问题6: 所有目标角度过大 (angle_rejected)"
echo "  原因: max_yaw_change 太小，所有目标都在背后/侧面"
echo "  解决:"
echo "    rosparam set /ydm_frontier_explorer/max_yaw_change 1.57  # 允许90度"
echo "    rosparam set /ydm_frontier_explorer/lambda_heading 30.0  # 降低角度惩罚"
echo ""
echo "问题7: 所有聚类都在冷却 (all_cooldown)"
echo "  原因: 所有目标最近都失败过"
echo "  解决: 等待cooldown过期，或重启节点清除cooldown状态"
echo ""
echo "=========================================="
echo " 监控命令"
echo "=========================================="
echo ""
echo "# 查看实时诊断输出（包含详细的失败原因）"
echo "rosrun ydm_exploration_planner ydm_frontier_explorer | grep -E '(Frontier|ComputeStance|Planning)'"
echo ""
echo "# 查看选中的目标"
echo "rostopic echo /ydm_frontier_explorer/selected_goal"
echo ""
echo "# 查看规划的路径"
echo "rostopic echo /ydm_frontier_explorer/global_plan"
echo ""
echo "# 查看统计信息"
echo "rosnode info /ydm_frontier_explorer"
echo ""
echo "=========================================="
