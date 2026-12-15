"""Common part of the demo launches: simulation, RViz and one arm marker per robot."""
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DUAL_POSES = f'0 0 0;3 0 {math.pi}'


def arguments(camera='true'):
    return [DeclareLaunchArgument('gui', default_value='true'),
            DeclareLaunchArgument('camera', default_value=camera),
            DeclareLaunchArgument('rviz', default_value='true')]


def rviz_config(names):
    share = get_package_share_directory('duopal_bringup')
    with open(os.path.join(share, 'rviz', 'duopal.rviz')) as f:
        config = yaml.safe_load(f)
    manager = config['Visualization Manager']
    manager['Displays'] = [d for d in manager['Displays']
                           if d['Class'] != 'rviz_common/Group' or d['Name'] in names]
    path = os.path.join(tempfile.mkdtemp(prefix='duopal_'), f'duopal_{len(names)}.rviz')
    with open(path, 'w') as f:
        yaml.safe_dump(config, f, sort_keys=False)
    return path


def demo(robots, world, **sim_args):
    share = get_package_share_directory('duopal_bringup')
    names = [f'tiago_{i + 1}' for i in range(robots)]
    args = dict(robots=str(robots), world=world, arm_cmd='effort',
                gui=LaunchConfiguration('gui'), camera=LaunchConfiguration('camera'), **sim_args)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments=args.items())
    show = IfCondition(LaunchConfiguration('rviz'))
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config(names)],
                parameters=[{'use_sim_time': True}], condition=show)
    markers = [Node(package='duopal_teleop', executable='arm_marker', output='screen',
                    arguments=['--ns', ns], condition=show) for ns in names]
    return [sim, rviz] + markers
