cmake_minimum_required(VERSION 3.8)
project(duopal_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(duopal_interfaces REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(duopal_control SHARED
  src/arm_model.cpp
  src/arm_impedance_controller.cpp
)
target_include_directories(duopal_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(duopal_control Eigen3::Eigen)
ament_target_dependencies(duopal_control
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  trajectory_msgs
  std_msgs
  duopal_interfaces
  orocos_kdl
  kdl_parser
  urdf
)
target_compile_definitions(duopal_control PRIVATE "DUOPAL_CONTROL_BUILDING_DLL")
target_compile_definitions(duopal_control PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")
pluginlib_export_plugin_description_file(controller_interface arm_impedance_plugin.xml)

install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/plot_arm_state.py scripts/carry_pose_analysis.py DESTINATION lib/${PROJECT_NAME})
install(TARGETS duopal_control
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

ament_export_include_directories(include)
ament_export_libraries(duopal_control)
ament_export_dependencies(controller_interface hardware_interface rclcpp_lifecycle
  realtime_tools trajectory_msgs duopal_interfaces orocos_kdl kdl_parser urdf)
ament_package()
