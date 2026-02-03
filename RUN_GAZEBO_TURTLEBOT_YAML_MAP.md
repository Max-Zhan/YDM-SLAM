# run_gazebo_turtlebot.sh 启动时加载的 YAML 梳理

> 目的：从 run_gazebo_turtlebot.sh 的启动链路出发，明确哪些 YAML 被加载、由谁加载、在哪个 launch 中加载。

## 1) 导航栈（move_base_flex）
脚本启动：
- roslaunch ydm_move_base_demo move_base_flex_ydm.launch

对应 launch：
- ros_ws/src/ydm_move_base_demo/launch/move_base_flex_ydm.launch

该 launch 加载的 YAML：
- ros_ws/src/ydm_move_base_demo/config/mbf_costmap_nav_params.yaml
- ros_ws/src/ydm_move_base_demo/config/costmap_common.yaml
- ros_ws/src/ydm_move_base_demo/config/global_costmap_ydm.yaml
- ros_ws/src/ydm_move_base_demo/config/local_costmap_ydm.yaml
- ros_ws/src/ydm_move_base_demo/config/mbf_planners.yaml
- ros_ws/src/ydm_move_base_demo/config/teb_local_planner.yaml（当 USE_TEB=1）
- ros_ws/src/ydm_move_base_demo/config/base_local_planner.yaml（当 USE_TEB=0）
- ros_ws/src/ydm_move_base_demo/config/mbf_recovery_behaviors.yaml

备注：
- 障碍物膨胀半径 inflation_radius 在 costmap_common.yaml 中生效。

## 2) 探索规划（ydm_exploration_planner）
脚本启动：
- roslaunch ydm_exploration_planner ydm_exploration.launch

对应 launch：
- ros_ws/src/ydm_exploration_planner/launch/ydm_exploration.launch

该 launch 加载的 YAML：
- ros_ws/src/ydm_exploration_planner/config/exploration.yaml

## 3) OctoMap / Costmap 构建器 / TF Bridge
脚本启动：
- roslaunch ydm_octomap_bridge tf_bridge.launch
- roslaunch ydm_octomap_bridge octomap_from_ydm.launch
- roslaunch ydm_octomap_bridge grid_mapping.launch

对应 launch：
- ros_ws/src/ydm_octomap_bridge/launch/tf_bridge.launch
- ros_ws/src/ydm_octomap_bridge/launch/octomap_from_ydm.launch
- ros_ws/src/ydm_octomap_bridge/launch/grid_mapping.launch

说明：
- 以上三个 launch 未通过 rosparam file 加载 YAML（参数在 launch 内部或由脚本传参）。

## 4) 其他相关文件（非 roslaunch YAML，但会影响行为）
- config/ydm_env.sh（环境变量集中配置）
- Examples/RGB-D/RealSense_D435i.yaml（ORB-SLAM3 传感器配置）

## 结论（快速定位）
- 导航相关参数（含 inflation_radius） → ydm_move_base_demo/config/costmap_common.yaml
- 探索算法参数 → ydm_exploration_planner/config/exploration.yaml
- OctoMap / grid_mapping → launch 内参数或 run_gazebo_turtlebot.sh 传参
