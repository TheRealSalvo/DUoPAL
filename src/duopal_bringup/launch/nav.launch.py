"""Namespaced Nav2 with AMCL for one robot; the initial pose is in the map (= world) frame."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from duopal_traffic.worlds import world_name

# package, executable, remappings; localization is always active, navigation can be paused.
LOCALIZATION = [
    ('nav2_map_server', 'map_server', []),
    ('nav2_amcl', 'amcl', []),
]
NAVIGATION = [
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


# Traffic rules that are off unless asked for.
SWITCHES = ('enable_r2', 'enable_r5')


def _setup(context):
    lc = lambda n: context.launch_configurations[n]
    ns = lc('ns')
    share = get_package_share_directory('duopal_bringup')
    with open(os.path.join(share, 'config', 'nav2.yaml')) as f:
        params = yaml.safe_load(f.read().replace('<ns>', ns))
    world = world_name(lc('world'))
    traffic = lc('traffic').lower() == 'true'
    params['map_server']['ros__parameters']['yaml_filename'] = lc('map') or os.path.join(
        share, 'maps', f'{world}.yaml')
    if traffic:
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = os.path.join(
            share, 'behavior_trees', 'navigate_with_traffic.xml')
        costmap = params['global_costmap']['global_costmap']['ros__parameters']
        costmap['filters'] = ['keepout_filter']
        costmap['keepout_filter'] = {'plugin': 'nav2_costmap_2d::KeepoutFilter',
                                     'filter_info_topic': f'/{ns}/traffic/keepout_info'}
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(lc('x')), 'y': float(lc('y')), 'z': 0.0, 'yaw': float(lc('yaw'))}
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    mppi['visualize'] = lc('visualize').lower() == 'true'
    mppi['TrajectoryVisualizer'] = {'trajectory_step': 50, 'time_step': 4}
    path = os.path.join(tempfile.mkdtemp(prefix='duopal_'), f'{ns}_nav2.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump({ns: params}, f)

    nodes = [Node(package=package, executable=name, name=name, namespace=ns, output='screen',
                  parameters=[path], remappings=remappings)
             for package, name, remappings in LOCALIZATION + NAVIGATION]
    nodes += [Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name=f'lifecycle_manager_{group}', namespace=ns, output='screen',
        parameters=[{'use_sim_time': True, 'autostart': autostart, 'bond_timeout': 10.0,
                     'node_names': [name for _, name, _ in servers]}])
        for group, servers, autostart in (
            ('localization', LOCALIZATION, True),
            ('navigation', NAVIGATION, lc('navigation_autostart').lower() == 'true'))]
    rules = os.path.join(share, 'config', 'traffic.yaml')
    nodes.append(Node(package='duopal_coordination', executable='cmd_gate', namespace=ns,
                      output='screen', parameters=[rules] if traffic else []))
    if traffic:
        nodes.append(Node(package='duopal_traffic', executable='robot_tracker', namespace=ns,
                          output='screen', parameters=[rules]))
        nodes.append(Node(package='duopal_traffic', executable='traffic_rules', namespace=ns,
                          output='screen', parameters=[rules, {'world': world,
                                                               'mode': lc('mode'),
                                                               **{n: lc(n).lower() == 'true'
                                                                  for n in SWITCHES}}]))
    return nodes


def generate_launch_description():
    args = [('ns', 'tiago_1'), ('x', '0.0'), ('y', '0.0'), ('yaw', '0.0'),
            ('world', 'duopal_room.sdf'),
            # Empty: the map of the world.
            ('map', ''),
            # Traffic rules, and the mode they start in: single or carrying.
            ('traffic', 'true'), ('mode', 'single'),
            ('enable_r2', 'false'), ('enable_r5', 'false'),
            # False: the navigation group waits for its lifecycle manager to be started.
            ('navigation_autostart', 'true'),
            # Publishes the MPPI trajectories.
            ('visualize', 'false')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
