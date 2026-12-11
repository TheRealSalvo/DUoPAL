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
