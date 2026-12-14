cmake_minimum_required(VERSION 3.8)
project(duopal_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)

add_executable(clock_relay src/clock_relay.cpp)
target_compile_features(clock_relay PRIVATE cxx_std_17)
ament_target_dependencies(clock_relay rclcpp rosgraph_msgs)
install(TARGETS clock_relay DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY worlds DESTINATION share/${PROJECT_NAME})
install(DIRECTORY models DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_package()
