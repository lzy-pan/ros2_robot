cmake_minimum_required(VERSION 3.8)

project(diff_chassis_nav)

find_package(ament_cmake REQUIRED)
# TTC critic 插件依赖（DWB 局部规划评分插件）
find_package(dwb_core REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

install(DIRECTORY
  config
  launch
  maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/auto_map.py
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------------------------------------------------------- TTC critic
add_library(ttc_critic SHARED src/ttc_critic.cpp)
ament_target_dependencies(ttc_critic
  dwb_core
  dwb_msgs
  nav_2d_msgs
  nav2_costmap_2d
  nav2_util
  pluginlib
  rclcpp
  sensor_msgs
  geometry_msgs
)
pluginlib_export_plugin_description_file(dwb_core critic_plugins.xml)

install(TARGETS ttc_critic
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(FILES critic_plugins.xml DESTINATION share/${PROJECT_NAME})

ament_package()
