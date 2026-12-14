cmake_minimum_required(VERSION 3.8)
project(duopal_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY behavior_trees launch config rviz maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mission_report.py scripts/stop_sim.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()
