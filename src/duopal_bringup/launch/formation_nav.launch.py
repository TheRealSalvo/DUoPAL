"""Nav2 of the virtual formation robot under /formation, with its pose and command nodes."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# package, executable, remappings
SERVERS = [
    ('nav2_planner', 'planner_server', []),
    ('nav2_controller', 'controller_server',
     [('cmd_vel', 'cmd_vel_nav'), ('/trajectories', 'trajectories')]),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_velocity_smoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
]


def generate_launch_description():
    with open(os.path.join(get_package_share_directory('duopal_bringup'), 'config',
                           'formation_nav2.yaml')) as f:
        config = yaml.safe_load(f)
    params = '/tmp/formation_nav2.yaml'
    with open(params, 'w') as f:
        yaml.safe_dump({'formation': config}, f)
    nodes = [Node(package=package, executable=name, name=name, namespace='formation',
                  output='screen', parameters=[params], remappings=remappings)
             for package, name, remappings in SERVERS]
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_formation', namespace='formation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 10.0,
                     'node_names': [name for _, name, _ in SERVERS]}]))
    truth = ParameterValue(LaunchConfiguration('use_ground_truth'), value_type=bool)
    nodes += [Node(package='duopal_coordination', executable='formation_pose', output='screen',
                   parameters=[{'use_ground_truth': truth}]),
              Node(package='duopal_coordination', executable='formation_cmd', output='screen')]
    return LaunchDescription([DeclareLaunchArgument('use_ground_truth', default_value='false')]
                             + nodes)
