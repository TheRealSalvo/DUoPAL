import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from duopal_description.urdf_tools import ARM_READY


def _setup(context, *args, **kwargs):
    lc = lambda n: context.launch_configurations[n]
    share = get_package_share_directory('duopal_bringup')
    inc = lambda f, a: IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', f)),
        launch_arguments=a.items())
    actions = [inc('world.launch.py', {'world': lc('world'), 'gui': lc('gui'),
                                        'render_engine': lc('render_engine')})]
    poses = [p.split() for p in lc('robot_poses').split(';')]
    names = [f'tiago_{i + 1}' for i in range(int(lc('robots')))]
    for i, (ns, (x, y, yaw)) in enumerate(zip(names, poses)):
        robot = inc('robot.launch.py', {'ns': ns, 'x': x, 'y': y, 'yaw': yaw,
                                        'camera': lc('camera'), 'arm_cmd': lc('arm_cmd'),
                                        'detachable': lc('detachable'),
                                        'base_type': lc('base_type'),
                                        'world_tf': lc('world_tf')})
        actions.append(TimerAction(period=8.0 + 3.0 * i, actions=[robot]))
    arm = 'arm_joint_impedance_controller' if lc('arm_cmd') == 'effort' else 'arm_controller'
    wait = Node(package='duopal_coordination', executable='wait_controllers', output='screen',
                arguments=['--controller', arm, '--namespaces'] + names
                + ['--posture'] + (lc('arm_pose').split() or [str(q) for q in ARM_READY]))
    ready = []
    if (lc('panel') or lc('detachable')).lower() == 'true':
        ready.append(inc('panel.launch.py',
                         dict(zip(('x', 'y', 'z', 'yaw'), lc('panel_pose').split()))))
    actions += [wait, RegisterEventHandler(OnProcessExit(
        target_action=wait,
        on_exit=lambda event, _: ready if event.returncode == 0 else []))]
    return actions


def generate_launch_description():
    args = [('robots', '1'), ('gui', 'false'), ('camera', 'true'), ('render_engine', 'ogre2'),
            ('arm_cmd', 'position'),
            ('base_type', 'omni_base'),
            ('world_tf', 'true'),
            ('world', 'duopal_empty.sdf'), ('detachable', 'false'), ('panel', ''),
            ('panel_pose', '1.34 0 0.755 0'),
            # Joint pose the arms are moved to at startup; empty: ready pose.
            ('arm_pose', ''),
            ('robot_poses', f'0 0 0;3 0 {math.pi}')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
