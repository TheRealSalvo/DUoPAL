"""Traffic scenario in its test world: both robots get their goals, RViz shows tracks, flags and plans."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SCENARIOS = ('crossing', 'hallway', 'corridor', 'station')


def _setup(context):
    scenario = LaunchConfiguration('scenario').perform(context)
    if scenario not in SCENARIOS:
        raise RuntimeError(f'scenario:={"|".join(SCENARIOS)}')
    world = f'traffic_{scenario}'
    share = get_package_share_directory('duopal_bringup')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': f'{world}.sdf', 'robots': '2', 'arm_cmd': 'effort', 'nav': 'true',
            'gui': LaunchConfiguration('gui'), 'camera': 'false',
            'traffic': LaunchConfiguration('traffic'),
            'enable_r2': LaunchConfiguration('enable_r2'),
            'enable_r5': LaunchConfiguration('enable_r5')}.items())
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(share, 'rviz', 'traffic.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))
    goals = Node(package='duopal_traffic', executable='traffic_scenario', output='screen',
                 parameters=[{'world': world}], condition=IfCondition(LaunchConfiguration('goals')))
    return [sim, rviz, goals]


def generate_launch_description():
    args = [('scenario', 'crossing'), ('gui', 'true'), ('rviz', 'true'), ('traffic', 'true'),
            ('goals', 'true'), ('enable_r2', 'false'), ('enable_r5', 'false')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
