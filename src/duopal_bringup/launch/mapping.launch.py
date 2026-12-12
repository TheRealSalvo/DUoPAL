"""SLAM run of tiago_1 in the room world; drive it with `ros2 run duopal_teleop drive_route`."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from duopal_description.urdf_tools import ARM_TUCK


def generate_launch_description():
    share = get_package_share_directory('duopal_bringup')
    with open(os.path.join(share, 'config', 'room.yaml')) as f:
        room = yaml.safe_load(f)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': 'duopal_room.sdf', 'gui': LaunchConfiguration('gui'), 'camera': 'false',
            'arm_cmd': 'effort', 'world_tf': 'false', 'state_rate': '100',
            'robot_poses': ' '.join(str(v) for v in room['mapping_start']),
            'arm_pose': ' '.join(str(v) for v in ARM_TUCK)}.items())
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                output='screen', parameters=[os.path.join(share, 'config', 'slam.yaml')])
    return LaunchDescription([DeclareLaunchArgument('gui', default_value='false'), sim, slam])
