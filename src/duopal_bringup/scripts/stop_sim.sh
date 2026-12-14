#!/bin/bash
# Stops the simulation processes in order and waits until none is left.
PATTERNS=('ros2 launch' 'controller_manager/spawner' 'parameter_bridge'
          'robot_state_publisher'
          'static_transform_publisher' 'panel_marker' 'ft_processor' 'payload_estimator' 'arm_marker'
          'single_grasp_test' 'approach_server' 'task_server' 'mission_supervisor' 'rviz2' 'dual_carry_test' 'formation_pose' 'formation_cmd' 'fragility_monitor' 'cmd_gate'
          'follower_admittance' 'panel_detector' 'station_marker_detector'
          'wait_controllers' 'panel_release' 'robot_tracker' 'traffic_rules' 'traffic_scenario'
          'slam_toolbox' 'drive_route' 'clock_relay' 'nav2_' 'ign gazebo' 'ruby')

list() { pgrep -af "$1" | grep -v -e "pgrep" -e "stop_sim" || true; }

for p in "${PATTERNS[@]}"; do
  found=$(list "$p")
  [ -z "$found" ] && continue
  echo "stopping '$p':"; echo "$found" | cut -c1-120 | sed 's/^/  /'
  pkill -f "$p" 2>/dev/null
  sleep 1
done

deadline=$((SECONDS + 10))
while [ $SECONDS -lt $deadline ]; do
  left=0
  for p in "${PATTERNS[@]}"; do [ -n "$(list "$p")" ] && left=1; done
  [ $left -eq 0 ] && break
  sleep 0.5
done

for p in "${PATTERNS[@]}"; do
  found=$(list "$p")
  [ -z "$found" ] && continue
  echo "kill -9 '$p':"; echo "$found" | cut -c1-120 | sed 's/^/  /'
  pkill -9 -f "$p" 2>/dev/null
done
echo "done"
