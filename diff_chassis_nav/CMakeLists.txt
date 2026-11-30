cmake_minimum_required(VERSION 3.8)

project(diff_chassis_nav)

find_package(ament_cmake REQUIRED)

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

ament_package()
