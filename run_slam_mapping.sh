#!/usr/bin/env bash
#
# run_slam_mapping.sh - SLAM + OctoMap + RViz（无导航）
#
# 用途：仅用于建图，不启动导航和探索功能
# 适合场景：
#   - 初次建图
#   - 手动遥控机器人建图
#   - 测试 SLAM 和 OctoMap 功能
#
# 使用方法：
#   ./run_slam_mapping.sh
#

export ENABLE_TF_BRIDGE=1
export ENABLE_OCTOMAP=1
export ENABLE_COSTMAP_BUILDER=0
export ENABLE_NAVIGATION=0
export ENABLE_EXPLORATION=0
export ENABLE_RVIZ=1

exec ./run_gazebo_turtlebot.sh
