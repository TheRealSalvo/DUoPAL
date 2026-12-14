import os
from os import pathsep

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODEL_PACKAGES = ['tiago_description', 'pmb2_description', 'pal_hey5_description',
                  'pal_gripper_description', 'pal_robotiq_description',
                  'omni_base_description', 'pal_urdf_utils', 'realsense2_description']


def _setup(context):
    share = [os.path.join(get_package_prefix(p), 'share') for p in MODEL_PACKAGES]
    share.append(os.path.join(get_package_share_directory('duopal_gazebo'), 'models'))
    share.append(os.path.join(get_package_share_directory('duopal_gazebo'), 'worlds'))
    plugin = os.path.join(get_package_prefix('gz_ros2_control'), 'lib')
    actions = []
    for var, val in (('IGN_GAZEBO_RESOURCE_PATH', share), ('GZ_SIM_RESOURCE_PATH', share),
                     ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', [plugin]),
                     ('GZ_SIM_SYSTEM_PLUGIN_PATH', [plugin])):
        old = os.environ.get(var)
        actions.append(SetEnvironmentVariable(var, pathsep.join(val + ([old] if old else []))))

    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(get_package_share_directory('duopal_gazebo'), 'worlds', world)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    engine = LaunchConfiguration('render_engine').perform(context)
    cmd = ['ign', 'gazebo', '-r', '--render-engine', engine, world]
    if not gui:
        cmd.insert(3, '-s')
    actions.append(ExecuteProcess(cmd=cmd, output='screen'))

    # The physics step publishes 1000 clocks per simulated second; with clock_rate the ROS
    # nodes receive fewer. The controllers in the simulator do not use /clock.
    rate = float(LaunchConfiguration('clock_rate').perform(context))
    remappings = [('/model/glass_panel/pose', '/glass_panel/pose')]
    if rate > 0:
        remappings.append(('/clock', '/clock_raw'))
        actions.append(Node(package='duopal_gazebo', executable='clock_relay',
                            parameters=[{'rate': rate}], output='screen'))
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                   '/model/glass_panel/pose@geometry_msgs/msg/PoseArray[ignition.msgs.Pose_V'],
        remappings=remappings, output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='duopal_empty.sdf'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('render_engine', default_value='ogre2'),
        # 0: /clock as the simulator publishes it.
        DeclareLaunchArgument('clock_rate', default_value='0'),
        OpaqueFunction(function=_setup),
    ])
