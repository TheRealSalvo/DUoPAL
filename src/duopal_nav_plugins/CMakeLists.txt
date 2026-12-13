cmake_minimum_required(VERSION 3.8)
project(duopal_nav_plugins)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

set(deps
  behaviortree_cpp_v3 duopal_interfaces geometry_msgs nav2_behavior_tree nav2_behaviors nav2_core
  nav2_costmap_2d nav2_util pluginlib rclcpp rclcpp_action rclcpp_lifecycle tf2 tf2_ros)

find_package(ament_cmake REQUIRED)
foreach(dep ${deps})
  find_package(${dep} REQUIRED)
endforeach()

add_library(duopal_traffic_bt_nodes SHARED src/bt_nodes.cpp)
target_compile_definitions(duopal_traffic_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(duopal_traffic_bt_nodes ${deps})

add_library(duopal_behaviors SHARED src/yield.cpp src/keep_right.cpp src/back_off.cpp)
ament_target_dependencies(duopal_behaviors ${deps})
pluginlib_export_plugin_description_file(nav2_core behaviors.xml)

install(TARGETS duopal_traffic_bt_nodes duopal_behaviors
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_package()
