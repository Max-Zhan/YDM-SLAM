cmake_minimum_required(VERSION 3.0.2)
project(ydm_exploration_planner)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
  nav_core
  costmap_2d
  pluginlib
  actionlib_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs visualization_msgs tf2_ros tf2_geometry_msgs nav_core costmap_2d pluginlib actionlib_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

set(YDM_FRONTIER_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/ydm_frontier_explorer.cpp)
if (EXISTS ${YDM_FRONTIER_SRC})
  add_executable(ydm_frontier_explorer src/ydm_frontier_explorer.cpp)
  target_link_libraries(ydm_frontier_explorer
    ${catkin_LIBRARIES}
  )
else()
  message(WARNING "ydm_frontier_explorer.cpp not found; skipping ydm_frontier_explorer build")
endif()

add_library(ydm_theta_star_planner src/ydm_theta_star_planner.cpp)

add_executable(teb_fail_monitor src/teb_fail_monitor.cpp)

target_link_libraries(ydm_theta_star_planner
  ${catkin_LIBRARIES}
)

target_link_libraries(teb_fail_monitor
  ${catkin_LIBRARIES}
)
