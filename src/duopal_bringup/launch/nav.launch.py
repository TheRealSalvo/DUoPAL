"""Namespaced Nav2 with AMCL for one robot; the initial pose is in the map (= world) frame."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

# package, executable, remappings
SERVERS = [
    ('nav2_map_server', 'map_server', []),
    ('nav2_amcl', 'amcl', []),
    ('nav2_planner', 'planner_server', []),
    # MPPI publishes its markers on an absolute topic.
    ('nav2_controller', 'controller_server',
     [('cmd_vel', 'cmd_vel_nav'), ('/trajectories', 'trajectories')]),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', []),
    ('nav2_velocity_smoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'coop/cmd_vel')]),
]


def _setup(context):
    lc = lambda n: context.launch_configurations[n]
    ns = lc('ns')
    share = get_package_share_directory('duopal_bringup')
    with open(os.path.join(share, 'config', 'nav2.yaml')) as f:
        params = yaml.safe_load(f.read().replace('<ns>', ns))
    params['map_server']['ros__parameters']['yaml_filename'] = lc('map')
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(lc('x')), 'y': float(lc('y')), 'z': 0.0, 'yaw': float(lc('yaw'))}
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    mppi['visualize'] = lc('visualize').lower() == 'true'
    mppi['TrajectoryVisualizer'] = {'trajectory_step': 50, 'time_step': 4}
    path = f'/tmp/{ns}_nav2.yaml'
    with open(path, 'w') as f:
        yaml.safe_dump({ns: params}, f)

    nodes = [Node(package=package, executable=name, name=name, namespace=ns, output='screen',
                  parameters=[path], remappings=remappings)
             for package, name, remappings in SERVERS]
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', namespace=ns, output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 10.0,
                     'node_names': [name for _, name, _ in SERVERS]}]))
    nodes.append(Node(package='duopal_coordination', executable='cmd_gate', namespace=ns,
                      output='screen'))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('duopal_bringup')
    args = [('ns', 'tiago_1'), ('x', '0.0'), ('y', '0.0'), ('yaw', '0.0'),
            ('map', os.path.join(share, 'maps', 'duopal_room.yaml')),
            # Publishes the MPPI trajectories.
            ('visualize', 'false')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
