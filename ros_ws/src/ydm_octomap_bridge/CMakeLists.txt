cmake_minimum_required(VERSION 3.0.2)
project(ydm_octomap_bridge)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  pcl_ros
  pcl_conversions
  tf2_ros
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2_geometry_msgs
)

find_package(PCL REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs pcl_ros pcl_conversions
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(pcd_dir_publisher src/pcd_dir_publisher.cpp)

target_link_libraries(pcd_dir_publisher
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

add_executable(map_odom_tf_bridge src/map_odom_tf_bridge.cpp)

target_link_libraries(map_odom_tf_bridge
  ${catkin_LIBRARIES}
)

add_executable(dynprob_grid_mapper src/dynprob_grid_mapper.cpp)

target_link_libraries(dynprob_grid_mapper
  ${catkin_LIBRARIES}
)

add_executable(voxel_filter_node src/voxel_filter_node.cpp)

target_link_libraries(voxel_filter_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
