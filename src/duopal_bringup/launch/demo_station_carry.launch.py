"""Station-to-station carry with the Gazebo window and RViz; the carry runs by itself."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('duopal_bringup')
    scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'station_carry.launch.py')),
        launch_arguments={n: LaunchConfiguration(n) for n in
                          ('gui', 'camera', 'use_ground_truth', 'world')}.items())
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(share, 'rviz', 'station_carry.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))
    test = Node(package='duopal_coordination', executable='station_carry_test', output='screen',
                arguments=['--use-ground-truth', LaunchConfiguration('use_ground_truth'),
                           '--world', LaunchConfiguration('world')])
    pending = [2]

    def released(event, context):
        pending[0] -= event.returncode == 0
        return [TimerAction(period=3.0, actions=[test])] if pending[0] == 0 else []

    def is_release(action):
        return isinstance(action, Node) and action.node_executable == 'panel_release'

    auto = RegisterEventHandler(OnProcessExit(target_action=is_release, on_exit=released),
                                condition=IfCondition(LaunchConfiguration('auto')))
    args = [('gui', 'true'), ('camera', 'true'), ('rviz', 'true'), ('auto', 'true'),
            ('use_ground_truth', 'false'), ('world', 'duopal_room.sdf')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [auto, scene, rviz])
