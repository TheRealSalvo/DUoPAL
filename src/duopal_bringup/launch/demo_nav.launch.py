"""Room world, both robots with Nav2, and RViz with one "2D Goal Pose" tool per robot."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('duopal_bringup')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': 'duopal_room.sdf', 'robots': '2', 'arm_cmd': 'effort', 'nav': 'true',
            'gui': LaunchConfiguration('gui'), 'camera': LaunchConfiguration('camera')}.items())
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(share, 'rviz', 'nav.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))
    args = [('gui', 'true'), ('camera', 'false'), ('rviz', 'true'), ('visualize', 'true')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [sim, rviz])
