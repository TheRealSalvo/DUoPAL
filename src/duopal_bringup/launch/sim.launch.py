import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from duopal_description.urdf_tools import ARM_READY, ARM_TUCK
from duopal_traffic.worlds import world_config


def _setup(context, *args, **kwargs):
    lc = lambda n: context.launch_configurations[n]
    share = get_package_share_directory('duopal_bringup')
    inc = lambda f, a: IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', f)),
        launch_arguments=a.items())
    actions = [inc('world.launch.py', {'world': lc('world'), 'gui': lc('gui'),
                                        'render_engine': lc('render_engine')})]
    nav = lc('nav').lower() == 'true'
    names = [f'tiago_{i + 1}' for i in range(int(lc('robots')))]
    poses, panel_pose = lc('robot_poses'), lc('panel_pose')
    config = world_config(lc('world'))
    if config:
        poses = poses or ';'.join(' '.join(map(str, config['spawn_poses'][ns])) for ns in names)
        if 'stations' in config:
            x, y, yaw = config['stations']['a']
            panel_pose = panel_pose or f'{x} {y} {config["panel_z"]} {yaw}'
    poses = [p.split() for p in (poses or f'0 0 0;3 0 {math.pi}').split(';')]
    panel_pose = (panel_pose or '1.34 0 0.755 0').split()
    for i, (ns, (x, y, yaw)) in enumerate(zip(names, poses)):
        robot = inc('robot.launch.py', {'ns': ns, 'x': x, 'y': y, 'yaw': yaw,
                                        'camera': lc('camera'), 'arm_cmd': lc('arm_cmd'),
                                        'camera_on_demand': lc('camera_on_demand'),
                                        'detachable': lc('detachable'),
                                        'base_type': lc('base_type'),
                                        # With Nav2, AMCL provides map -> odom.
                                        'world_tf': 'false' if nav else lc('world_tf'),
                                        'state_rate': context.launch_configurations.get(
                                            'state_rate', '100' if nav else '0')})
        actions.append(TimerAction(period=8.0 + 3.0 * i, actions=[robot]))
    arm = 'arm_joint_impedance_controller' if lc('arm_cmd') == 'effort' else 'arm_controller'
    wait = Node(package='duopal_coordination', executable='wait_controllers', output='screen',
                arguments=['--controller', arm, '--namespaces'] + names
                + ['--posture'] + (lc('arm_pose').split()
                                   or [str(q) for q in (ARM_TUCK if nav else ARM_READY)]))
    ready = []
    if nav:
        ready.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          arguments=['--frame-id', 'world', '--child-frame-id', 'map']))
        ready += [inc('nav.launch.py', {'ns': ns, 'x': x, 'y': y, 'yaw': yaw,
                                        'world': lc('world'), 'traffic': lc('traffic'),
                                        'enable_r2': lc('enable_r2'),
                                        'enable_r5': lc('enable_r5'),
                                        'navigation_autostart': lc('navigation_autostart')})
                  for ns, (x, y, yaw) in zip(names, poses)]
    if (lc('panel') or lc('detachable')).lower() == 'true':
        ready.append(inc('panel.launch.py',
                         dict(zip(('x', 'y', 'z', 'yaw'), panel_pose))))
    actions += [wait, RegisterEventHandler(OnProcessExit(
        target_action=wait,
        on_exit=lambda event, _: ready if event.returncode == 0 else []))]
    return actions


def generate_launch_description():
    args = [('robots', '1'), ('gui', 'false'), ('camera', 'true'), ('render_engine', 'ogre2'),
            ('camera_on_demand', 'true'),
            ('arm_cmd', 'position'),
            ('base_type', 'omni_base'),
            ('world_tf', 'true'),
            ('world', 'duopal_empty.sdf'), ('detachable', 'false'), ('panel', ''),
            ('nav', 'false'), ('navigation_autostart', 'true'),
            # Traffic rules of the navigation.
            ('traffic', 'true'), ('enable_r2', 'false'), ('enable_r5', 'false'),
            # Empty poses: the world's configuration file if it has one, the test layout otherwise.
            ('panel_pose', ''), ('robot_poses', ''),
            # Joint pose the arms are moved to at startup; empty: ready, tucked with nav.
            ('arm_pose', '')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
