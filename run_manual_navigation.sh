#!/usr/bin/env bash
#
# run_manual_navigation.sh - 完整导航（无自主探索）
#
# 用途：启动完整导航栈，但不启用自主探索，需要手动发送导航目标
# 适合场景：
#   - 手动控制机器人导航
#   - 在 RViz 中手动发送 2D Nav Goal
#   - 测试导航功能
#   - 不需要自主探索的场景
#
# 使用方法：
#   ./run_manual_navigation.sh
#
# 在 RViz 中使用 "2D Nav Goal" 工具发送导航目标
#

export ENABLE_TF_BRIDGE=1
export ENABLE_OCTOMAP=1
export ENABLE_COSTMAP_BUILDER=1
export ENABLE_NAVIGATION=1
export ENABLE_EXPLORATION=0
export ENABLE_RVIZ=1

exec ./run_gazebo_turtlebot.sh
