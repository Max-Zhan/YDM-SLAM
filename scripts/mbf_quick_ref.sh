#!/usr/bin/env bash
# move_base_flex 快速参考

cat << 'EOF'
╔══════════════════════════════════════════════════════════════╗
║          move_base_flex 快速参考                              ║
╚══════════════════════════════════════════════════════════════╝

📦 安装
────────────────────────────────────────────────────────────────
  ./install_move_base_flex.sh

🚀 启动
────────────────────────────────────────────────────────────────
  # 使用 move_base_flex
  roslaunch ydm_octomap_bridge ydm_all_in_one.launch \
    use_move_base_flex:=true

  # 使用 move_base (默认)
  roslaunch ydm_octomap_bridge ydm_all_in_one.launch \
    use_move_base_flex:=false

🔍 检查状态
────────────────────────────────────────────────────────────────
  # 节点运行
  rosnode list | grep move_base_flex

  # 导航状态
  rostopic echo /move_base_flex/status

  # 当前规划器
  rosparam get /move_base_flex/current_planner

  # 当前控制器
  rosparam get /move_base_flex/current_controller

🔄 切换规划器
────────────────────────────────────────────────────────────────
  # YdmThetaStar (高级规划，动态环境)
  rosservice call /move_base_flex/set_planner \
    "planner: 'YdmThetaStar'"

  # Navfn (快速规划，静态环境)
  rosservice call /move_base_flex/set_planner \
    "planner: 'Navfn'"

  # GlobalPlanner (平衡性能)
  rosservice call /move_base_flex/set_planner \
    "planner: 'GlobalPlanner'"

🎮 切换控制器
────────────────────────────────────────────────────────────────
  # TrajectoryPlanner (快速响应)
  rosservice call /move_base_flex/set_controller \
    "controller: 'TrajectoryPlanner'"

  # TEB (平滑轨迹)
  rosservice call /move_base_flex/set_controller \
    "controller: 'TEB'"

🔧 恢复行为
────────────────────────────────────────────────────────────────
  # 清除代价地图
  rosservice call /move_base_flex/clear_costmaps "{}"

  # 执行旋转恢复
  rosservice call /move_base_flex/recovery \
    "behavior: 'rotate_recovery'"

  # 启用/禁用恢复行为
  rosparam set /move_base_flex/recovery_enabled true

📊 监控
────────────────────────────────────────────────────────────────
  # 全局路径
  rostopic echo /move_base_flex/YdmThetaStar/plan

  # 局部路径
  rostopic echo /move_base_flex/TrajectoryPlanner/local_plan

  # 错误信息
  rostopic echo /move_base_flex/result

  # 规划频率
  rostopic hz /move_base_flex/YdmThetaStar/plan

  # 控制频率
  rostopic hz /cmd_vel

🐛 调试
────────────────────────────────────────────────────────────────
  # 查看节点信息
  rosnode info /move_base_flex

  # 查看参数
  rosparam list | grep move_base_flex

  # 查看日志
  rosservice call /rosout/get_loggers

  # 设置日志级别
  rosservice call /move_base_flex/set_logger_level \
    "logger: 'ros.move_base_flex' level: 'debug'"

⚙️  配置文件
────────────────────────────────────────────────────────────────
  核心参数:
    ros_ws/src/ydm_move_base_demo/config/
      mbf_costmap_nav_params.yaml

  规划器:
    ros_ws/src/ydm_move_base_demo/config/
      mbf_planners.yaml

  恢复行为:
    ros_ws/src/ydm_move_base_demo/config/
      mbf_recovery_behaviors.yaml

  启动文件:
    ros_ws/src/ydm_move_base_demo/launch/
      move_base_flex_ydm.launch

📚 文档
────────────────────────────────────────────────────────────────
  MOVE_BASE_FLEX_SETUP.md      - 完整设置指南
  MOVE_BASE_FLEX_MIGRATION.md  - 迁移指南
  MOVE_BASE_VS_MBF.md           - 对比分析

🆘 常见问题
────────────────────────────────────────────────────────────────
  Q: 规划器未找到
  A: rospack plugins --attrib=plugin nav_core
     cd ros_ws && catkin_make && source devel/setup.bash

  Q: Action 服务器超时
  A: rosnode list | grep move_base_flex
     检查节点是否运行

  Q: 规划失败
  A: rostopic echo /move_base_flex/result
     查看详细错误代码

  Q: 如何回滚到 move_base
  A: roslaunch ydm_octomap_bridge ydm_all_in_one.launch \
       use_move_base_flex:=false

╔══════════════════════════════════════════════════════════════╗
║  提示: 使用 'rosservice list | grep move_base_flex'          ║
║        查看所有可用的服务                                      ║
╚══════════════════════════════════════════════════════════════╝
EOF
