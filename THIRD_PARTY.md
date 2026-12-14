# Third-party code

What this repository copies or adapts from others. The rest of the `duopal_*` packages was written for this project
and is under Apache-2.0 (the `LICENSE` file of each package).

## Vendored packages (unmodified)

Each folder holds the upstream `LICENSE`.

| Folder in `src/` | Source | Commit | Licence |
|---|---|---|---|
| `tiago_description` | https://github.com/pal-robotics/tiago_robot | `734095c` | Apache-2.0 |
| `pmb2_description` | https://github.com/pal-robotics/pmb2_robot | `e658413` | Apache-2.0 |
| `pal_gripper_description` | https://github.com/pal-robotics/pal_gripper | `b6352e3` | Apache-2.0 |
| `pal_hey5_description` | https://github.com/pal-robotics/pal_hey5 | `344de44` | Apache-2.0 |
| `pal_robotiq_description` | https://github.com/pal-robotics/pal_robotiq_gripper | `44c99f6` | Apache-2.0 |
| `pal_urdf_utils` | https://github.com/pal-robotics/pal_urdf_utils | `f587100` | Apache-2.0 |
| `launch_pal` | https://github.com/pal-robotics/launch_pal | `a576309` | Apache-2.0 |

## Copied or adapted files

| What | Source | Version | Licence | Files here |
|---|---|---|---|---|
| Impedance controller plugin skeleton, then rewritten; original code by ICube Laboratory | Robotics Lab course `ros2_iiwa`, `iiwa_controllers/impedance_controller` (https://github.com/RoboticsLab2026/ros2_iiwa) | `2df0977` | Apache-2.0 | `src/duopal_control/`: `include/duopal_control/arm_impedance_controller.hpp`, `src/arm_impedance_controller.cpp`, `arm_impedance_plugin.xml`, `CMakeLists.txt` |
| Symbol visibility header (PAL Robotics), macros renamed | same | `2df0977` | Apache-2.0 | `src/duopal_control/include/duopal_control/visibility_control.h` |
| Docker image and scripts, adapted | Robotics Lab course `ros2_docker_scripts` (https://github.com/RoboticsLab2026/ros2_docker_scripts) | `cd5716f` | no licence file | `docker/` |
| Controller configurations | `tiago_robot/tiago_controller_configuration` | `734095c` | Apache-2.0 | `src/duopal_bringup/config/`: `arm_controller.yaml`, `head_controller.yaml`, `torso_controller.yaml`, `ft_sensor_controller.yaml`, `joint_state_broadcaster.yaml` |
| Gripper controller configuration | `pal_gripper/pal_gripper_controller_configuration` | `b6352e3` | Apache-2.0 | `src/duopal_bringup/config/gripper_controller.yaml` |
| Base controller configuration | `pmb2_robot/pmb2_controller_configuration` | `e658413` | Apache-2.0 | `src/duopal_bringup/config/mobile_base_controller.yaml` |
| Joint values of the `home` motion (arm tucked) | `tiago_robot/tiago_bringup` | `734095c` | Apache-2.0 | `ARM_TUCK` in `src/duopal_description/duopal_description/urdf_tools.py` |
| Nav2 parameters: `plugin_lib_names` copied, the rest rewritten | `nav2_bringup/params/nav2_params.yaml` | 1.1.20 | Apache-2.0 | `src/duopal_bringup/config/nav2.yaml` |
| Behaviour tree `navigate_to_pose_w_replanning_and_recovery`, extended with traffic rules | `nav2_bt_navigator` | 1.1.20 | Apache-2.0 | `src/duopal_bringup/behavior_trees/navigate_with_traffic.xml` |

The course repositories `ros2_kdl_package` (`9f3128d`), `ros2_fra2mo` (`23069d6`) and `ros2_iiwa_description`
(`a153568`) were read as style references; nothing was copied from them.
