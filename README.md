# DUoPAL — two TIAGo robots carry a glass panel

Robotics Lab final project, Università di Napoli Federico II — Salvatore Attanasio.

## 1. What it does

Two TIAGo mobile manipulators, simulated in Ignition Gazebo Fortress with ROS 2 Humble, carry a fragile glass panel
(1.0 × 0.4 × 0.01 m, 1 kg) from station A to station B. Each drives to the panel on its own, finds it with its camera,
and the two grasp it together. `tiago_1` then leads and `tiago_2` follows by the force it feels on its wrist. The panel
counts as broken if the internal force exceeds 15 N or its tilt exceeds 5°.

![Paths of the two robots and of the panel](media/trajectory.png)

**[Video of the mission](https://github.com/TheRealSalvo/DUoPAL/releases/download/v1.0/duopal_mission.mp4)** (10x speed) · **[Rosbag of the reference run](https://github.com/TheRealSalvo/DUoPAL/releases/download/v1.0/duopal_reference_run.tar.zst)** (78 MB)

## 2. Grading map

| Topic | Where it is |
|---|---|
| Robot roles and collaboration | Physical co-manipulation: the leader `tiago_1` is driven by a navigation stack, the follower `tiago_2` only by the wrench transmitted through the panel (`follower_admittance`) |
| ROS architecture | Topics, services (`/mission_supervisor/start`, detector requests, monitor arming), 4 kinds of actions, lifecycle nodes switched by the supervisor |
| Custom worlds | `duopal_room` (SLAM map), `duopal_warehouse`, `duopal_factory` in `duopal_gazebo` |
| Arm controller | `duopal_control/ArmImpedanceController`: torque-controlled impedance with gravity compensation |
| Arm motion | Joint space and Cartesian, both commanded through topics |
| Navigation | AMCL + Nav2 on each robot, a third Nav2 stack for the pair, vision-based docking on ArUco markers |
| Vision | Markerless panel pose from the RGB-D cloud, station pose from ArUco tags |
| Code | Several nodes in Python and C++, one configurable launch file |

## 3. Requirements and container

Host: Linux with X11 and Docker usable without `sudo`; about 15 GB of free disk. No GPU is needed. Tested on
Ubuntu 22.04, Docker 29, AMD Ryzen 7 8840HS, 14 GB RAM.

```bash
git clone https://github.com/TheRealSalvo/DUoPAL.git ~/duopal_ws
cd ~/duopal_ws
./docker/docker_build_image.sh duopal
./docker/docker_run_container.sh duopal duopal_cont duopal_ws     # opens a shell in the container
```

Inside the container:

```bash
cd ~/duopal_ws
colcon build
source install/setup.bash
```

The third argument of `docker_run_container.sh` is the folder of the repository, relative to your home. For another
shell in the running container, run `./docker/docker_connect.sh duopal_cont` on the host. The container is removed
when its first shell exits.

## 4. Run the mission

```bash
ros2 launch duopal_bringup duopal.launch.py                              # Gazebo window and RViz
ros2 launch duopal_bringup duopal.launch.py gui:=false rviz:=false       # headless, fastest
```

The mission starts by itself. Both robots leave the start zone, drive to station A, grasp the panel, carry it around
the shelf row and place it on station B. The current state is shown above the map in RViz and on `/mission/state`.

**Time:** the simulation runs well below real time. Headless, on the laptop above: about 5.5 minutes of simulated time
in about 20 minutes (real-time factor 0.27). With the windows open it is slower.

**Stop** with `Ctrl+C`, or from another shell with `ros2 run duopal_bringup stop_sim.sh`. Use a fresh launch for each
run.

| Argument | Default | Meaning |
|---|---|---|
| `world` | `duopal_room.sdf` | or `duopal_warehouse.sdf`, `duopal_factory.sdf` |
| `panel_station`, `from_station`, `to_station` | `a`, `a`, `b` | where the panel is, and the carry |
| `tiago_1_pose`, `tiago_2_pose` | from the world | start pose `'x y yaw'` |
| `gui`, `rviz` | `true` | Gazebo window, RViz |
| `auto_start` | `true` | `false`: wait for `ros2 service call /mission_supervisor/start std_srvs/srv/Trigger` |
| `use_ground_truth` | `false` | debug only: true poses instead of perception |
| `max_f_int`, `max_tilt_deg` | `15.0`, `5.0` | fragility thresholds |
| `fail_panel_detection` | `0` | test: number of panel detections of `tiago_1` that fail |
| `out` | `~/duopal_ws/log_run/mission` | outputs: `timeline.csv`, one report per step, `summary.json` |
| `record_bag`, `bag_path` | `false`, in `out` | record a rosbag of the run |

A failed step is retried once where that is safe. If it fails again, or the panel is about to break, the mission goes
to `SAFE_STOP`: both bases stop and a held panel stays in the grippers.

## 5. Success metrics

A mission succeeds if all of these hold, measured on the simulator ground truth:

- final state `DONE`;
- each robot's slot error at station A at most 3 cm and 3°;
- panel placement error on stand B at most 3 cm and 3°;
- peak internal force below 15 N and peak tilt below 5°;
- the robots (footprint to footprint) never closer than 0.6 m.

The supervisor writes the verdict to `summary.json`. For the figures and the table, record the run and then build the
report:

```bash
ros2 launch duopal_bringup duopal.launch.py gui:=false rviz:=false record_bag:=true \
  out:=$HOME/duopal_ws/log_run/run bag_path:=$HOME/duopal_ws/log_run/bag
# when /mission/state is DONE, stop the launch with Ctrl+C
ros2 run duopal_bringup mission_report.py ~/duopal_ws/log_run/bag ~/duopal_ws/log_run/run ~/duopal_ws/log_run/report
```

`bag_path` must not exist yet.

### Reference run

Headless run of the room mission on the laptop above (also in [media/metrics.md](media/metrics.md)):

**Result: SUCCESS**. 324.3 s simulated, 1306.1 s real (RTF 0.248).

Errors and distances are from the simulator ground truth; "perceived" is what the robots measured themselves.

| Criterion | Value | Perceived | Limit | Result |
|---|---|---|---|---|
| Final state | DONE |  | DONE | pass |
| Slot error, tiago_1 | 1.43 cm / -0.43 deg | 0.59 cm / 0.57 deg | <= 3 cm / 3 deg | pass |
| Slot error, tiago_2 | 1.26 cm / 0.18 deg | 0.78 cm / -0.17 deg | <= 3 cm / 3 deg | pass |
| Panel placement error on stand B | 0.86 cm / -0.48 deg | 0.47 cm / -0.51 deg | <= 3 cm / 3 deg | pass |
| Peak internal force, \|F_int\| | 3.421 N |  | < 15 N | pass |
| Peak panel tilt | 0.109 deg |  | < 5 deg | pass |
| Minimum robot-robot distance (footprints) | 1.608 m |  | >= 0.6 m | pass |

Runs are not identical. Over three headless runs on this laptop, all successful, the peak internal force was between
3.4 and 10.1 N and the placement error between 0.9 and 1.2 cm.

![Time per mission state](media/timeline.png)

![Internal force and tilt](media/fragility.png)

## 6. Replay without simulating

Download [`duopal_reference_run.tar.zst`](https://github.com/TheRealSalvo/DUoPAL/releases/download/v1.0/duopal_reference_run.tar.zst) into `~/duopal_ws`, then unpack it on the host:

```bash
cd ~/duopal_ws && mkdir -p log_run && tar --zstd -xf duopal_reference_run.tar.zst -C log_run
```

The workspace must be built (section 3). In two shells of the container:

```bash
ros2 bag play ~/duopal_ws/log_run/duopal_reference_run/bag -r 2
```

```bash
rviz2 -d $(ros2 pkg prefix duopal_bringup)/share/duopal_bringup/rviz/mission.rviz --ros-args -p use_sim_time:=true
```

Start RViz right after the player. The bag holds simulated time, so `-r 1` plays at the speed of the simulation. The
two camera views stay empty: images are not recorded. The report of section 5 can be rebuilt from the same download:

```bash
cd ~/duopal_ws/log_run/duopal_reference_run && ros2 run duopal_bringup mission_report.py bag run report
```

## 7. Single robot

One TIAGo in an empty world, with the base and the arm controllers commanded through topics.

```bash
ros2 launch duopal_bringup demo_single.launch.py                              # Gazebo window and RViz
ros2 launch duopal_bringup demo_single.launch.py gui:=false rviz:=false       # headless
```

Wait for `arms holding` in the output; run the commands below in a second shell of the container. In RViz the arm can
also be moved with the marker on the gripper (right click for the menu).

**Base**, with the keyboard (`i` `,` forward and back, `j` `l` turn, `J` `L` strafe, `k` stop):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5 \
  -r cmd_vel:=/tiago_1/mobile_base_controller/reference_unstamped
```

**Joint impedance controller** (active at start): the seven joint positions [rad] and the duration of the motion.

```bash
ros2 topic pub --once /tiago_1/arm_joint_impedance_controller/joint_goal trajectory_msgs/msg/JointTrajectoryPoint \
  "{positions: [0.6, 0.2, -1.0, 1.5, 0.0, 0.6, 0.0], time_from_start: {sec: 4}}"
```

The first and fourth joints move and the arm stops at the goal.

**Cartesian impedance controller**: switch to it, then send the pose of the gripper in the torso frame.

```bash
ros2 control switch_controllers -c /tiago_1/controller_manager \
  --deactivate arm_joint_impedance_controller --activate arm_cartesian_impedance_controller

ros2 topic pub --once /tiago_1/arm_cartesian_impedance_controller/cartesian_goal duopal_interfaces/msg/CartesianGoal \
  "{pose: {header: {frame_id: torso_lift_link}, pose: {position: {x: 0.85, y: -0.14, z: -0.18},
    orientation: {x: 0.956, y: 0.267, z: 0.053, w: 0.109}}}, duration: {sec: 4}}"
```

After the joint goal above, this moves the gripper straight up by about 10 cm. The current pose is on
`/tiago_1/arm_cartesian_impedance_controller/state` (`ee_pose`). To go back to the joint controller:

```bash
ros2 control switch_controllers -c /tiago_1/controller_manager \
  --deactivate arm_cartesian_impedance_controller --activate arm_joint_impedance_controller
```

## 8. Architecture

| Package | Content |
|---|---|
| `duopal_mission` | action servers (`approach`, `grasp`, `transport`, `place`) and the mission supervisor |
| `duopal_coordination` | cooperative carry: admittance, formation pose and command, fragility monitor, wrist F/T |
| `duopal_perception` | panel detection from the depth cloud, ArUco station detection (lifecycle nodes) |
| `duopal_control` | arm impedance controller (C++, `ros2_control` plugin) |
| `duopal_traffic`, `duopal_nav_plugins` | traffic rules between the two robots, as Nav2 behaviour tree nodes |
| `duopal_description`, `duopal_gazebo` | robot URDF processing, worlds and models |
| `duopal_interfaces`, `duopal_bringup`, `duopal_teleop` | interfaces, launch files and configuration, teleoperation |

The `pal_*`, `pmb2_description`, `tiago_description` and `launch_pal` folders are unmodified PAL packages.

| Node | Role |
|---|---|
| `mission_supervisor` | state machine, calls the actions, switches the lifecycle groups, writes the verdict |
| `approach_server` (one per robot) | Nav2 to the station, panel detection, ArUco docking |
| `task_server` | the steps that need both robots |
| `panel_detector`, `station_marker_detector` (per robot) | vision |
| `formation_pose`, `formation_cmd` | the pair as one virtual robot for Nav2; its velocity to the leader |
| `follower_admittance` | follower base velocity from the wrist wrench |
| `fragility_monitor` | internal force and tilt of the panel, on `/panel_monitor/...` |

| Action | What it does |
|---|---|
| `/tiago_1/approach`, `/tiago_2/approach` | drive to the slot at a station, arm to the carry pose |
| `/mission/grasp` | both grasp the panel and lift it |
| `/mission/transport` | carry it over the stand of the target station |
| `/mission/place` | lower, release, back off, tuck the arms |

```
INIT → APPROACH → GRASP → TRANSPORT → PLACE → DONE
          any state ──(failure or panel about to break)──→ SAFE_STOP
```

**Lifecycle groups**, switched at each transition so that only what a state needs is active: the two detectors of each
robot, each robot's Nav2 navigation group, and the `/formation` Nav2 stack. Localization stays active.

## 9. Known limitations

- The simulation runs well below real time without a GPU.
- A single robot cannot lift the panel: its wrist effort limit is exceeded.
- The follower has no position term: it lags by about 10 cm and tracks turns poorly, so the pair keeps its heading
  and turns at no more than 0.05 rad/s.
- The carry is limited to 0.1 m/s.
- Off-centre grasps leave a preload on the wrist; the payload estimate is then rejected and the pair carries without
  payload compensation.
- At the start of the last leg the leader's arm hides the station B marker; until it is seen, that leg uses the map.
- Fragility is judged by one shared monitor from the true panel tilt and the two wrist forces.
- Two traffic rules (keep right head-on, station etiquette) are off by default because they do not always end cleanly.
- The mecanum wheel effort limit is raised from PAL's 6 N·m to 20 N·m, or lateral motion stalls.
- The warehouse and factory maps are drawn from the world geometry, not recorded with SLAM. The full mission has been
  run in the room and in the warehouse, not in the factory.
- If Gazebo stays empty for more than a minute after a launch, stop it and launch again.

## 10. Credits and licence

- Prof. Mario Selvaggio and the Robotics Lab course, Università di Napoli Federico II: course material, Docker scripts
  and the impedance controller skeleton (`ros2_iiwa`, derived from ICube Laboratory's code).
- PAL Robotics: the TIAGo description packages and controller configurations.
- Software used: ROS 2 Humble; Ignition Gazebo Fortress with its DetachableJoint and ForceTorque systems; `ros_gz`;
  `gz_ros2_control`; `ros2_control` and `ros2_controllers` (`mecanum_drive_controller`,
  `force_torque_sensor_broadcaster`, `joint_trajectory_controller`, `joint_state_broadcaster`); Nav2 (MPPI controller,
  NavFn, AMCL, map server, BT navigator); slam_toolbox (room map); Orocos KDL; OpenCV (ArUco); NumPy, SciPy,
  Matplotlib; Cyclone DDS; rosbag2 and RViz 2.
- Developed with the assistance of Claude (Anthropic) as a coding assistant.

The `duopal_*` packages are under Apache-2.0. Sources and licences of copied code: [THIRD_PARTY.md](THIRD_PARTY.md).
