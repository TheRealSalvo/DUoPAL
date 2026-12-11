import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _setup(context, *args, **kwargs):
    lc = lambda n: context.launch_configurations[n]
    share = get_package_share_directory('duopal_bringup')
    inc = lambda f, a: IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', f)),
        launch_arguments=a.items())
    actions = [inc('world.launch.py', {'world': lc('world'), 'gui': lc('gui'),
                                        'render_engine': lc('render_engine')})]
    poses = [('tiago_1', 0.0, 0.0, 0.0), ('tiago_2', 3.0, 0.0, math.pi)]
    for i, (ns, x, y, yaw) in enumerate(poses[:int(lc('robots'))]):
        robot = inc('robot.launch.py', {'ns': ns, 'x': str(x), 'y': str(y), 'yaw': str(yaw),
                                        'camera': lc('camera'), 'arm_cmd': lc('arm_cmd'),
                                        'detachable': lc('detachable')})
        actions.append(TimerAction(period=8.0 + 3.0 * i, actions=[robot]))
    return actions


def generate_launch_description():
    args = [('robots', '1'), ('gui', 'false'), ('camera', 'true'), ('render_engine', 'ogre2'),
            ('arm_cmd', 'position'),
            ('world', 'duopal_empty.sdf'), ('detachable', 'false')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
