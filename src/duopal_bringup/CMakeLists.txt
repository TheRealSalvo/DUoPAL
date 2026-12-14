cmake_minimum_required(VERSION 3.8)
project(duopal_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY behavior_trees launch config rviz maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/stop_sim.sh DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # The full mission in simulation: only on request.
  option(DUOPAL_SLOW_TESTS "Add the mission test to colcon test" OFF)
  if(DUOPAL_SLOW_TESTS)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(test/test_mission.py TIMEOUT 5400)
  endif()
endif()

ament_package()
