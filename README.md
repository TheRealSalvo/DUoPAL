# DUoPAL — cooperative glass-panel transport with two TIAGo robots

Robotics Lab final project (Università di Napoli Federico II). Two TIAGo mobile manipulators, simulated in
Ignition Gazebo Fortress with ROS 2 Humble, find a glass panel with their RGB-D cameras, grasp it, and carry it
together through a cluttered world without exceeding a maximum interaction force.

## Quick start (Docker)
```bash
./docker/docker_build_image.sh duopal
./docker/docker_run_container.sh duopal duopal_cont <path of the repo relative to $HOME>
# inside the container
cd ~/duopal_ws && colcon build && source install/setup.bash
```

Example: `./docker/docker_run_container.sh duopal duopal_cont RoboticsLabProject/duopal_ws`

## Build
The workspace builds inside the container with plain `colcon build` (`colcon_defaults.yaml` gives
`--symlink-install` and no tests). Rebuild after adding files, interfaces or entry points.
The station markers use `cv2.aruco.DetectorParameters_create`, which OpenCV 4.7 removed; the image has 4.5.4.

## Run
```bash
ros2 launch duopal_bringup duopal.launch.py             # the whole mission, Gazebo and RViz
ros2 launch duopal_bringup duopal.launch.py gui:=false  # without the Gazebo window, faster
ros2 run duopal_bringup stop_sim.sh                     # stop everything before the next launch
```
Both robots start in the start zone, drive to station A, find the panel with their own cameras, grasp it together,
carry it to station B and place it. A supervisor runs the steps through ROS 2 actions; `/mission/state` shows where
it is. If the panel is about to break, or a step fails twice, everything stops and the panel stays in the grippers.
Every run ends with `summary.json` in the output directory (`out`, by default `log_run/mission` in the workspace): each
criterion with its value, its limit and the verdict.

Main arguments: `gui`, `rviz`, `world`, `panel_station`, `from_station`, `to_station`, `auto_start`,
`camera_on_demand`, `use_ground_truth` (debug only), `clock_rate`, `out`, and the limits of the verdict
(`max_f_int`, `max_tilt_deg`, `max_slot_error_cm`, `max_placement_error_cm`, ...). The simulation runs well below real
time without a GPU.

## Tests
```bash
cd ~/duopal_ws/src && python3 -m pytest -q -p no:cacheprovider duopal_coordination/test duopal_perception/test duopal_traffic/test duopal_mission/test
```
The full mission as a test (headless, ground truth, about 20 minutes, not run by a plain `colcon test`):
```bash
cd ~/duopal_ws
colcon build --packages-select duopal_bringup --cmake-args -DBUILD_TESTING=ON -DDUOPAL_SLOW_TESTS=ON
colcon test --packages-select duopal_bringup && colcon test-result --verbose
```

## Packages
| Package | Content |
|---|---|
| `duopal_mission` | action servers (`approach`, `grasp`, `transport`, `place`) and the mission supervisor |
| `duopal_coordination` | cooperative carry: admittance, formation pose and command, fragility monitor, F/T |
| `duopal_perception` | panel detection from the depth cloud, ArUco station detection (lifecycle nodes) |
| `duopal_traffic`, `duopal_nav_plugins` | traffic rules of single robots |
| `duopal_control` | arm impedance controllers |
| `duopal_description`, `duopal_gazebo` | robot URDF processing, worlds, models and the `/clock` relay |
| `duopal_interfaces`, `duopal_bringup`, `duopal_teleop` | interfaces, launches and configs, teleoperation |
