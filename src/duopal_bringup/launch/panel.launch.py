import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

POSE_TOPIC = '/model/glass_panel/pose'


def _setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    model = os.path.join(get_package_share_directory('duopal_gazebo'),
                         'models', 'glass_panel', 'model.sdf')
    actions = [Node(package='ros_gz_sim', executable='create', output='screen',
                    arguments=['-name', 'glass_panel', '-file', model, '-x', lc('x'),
                               '-y', lc('y'), '-z', lc('z'), '-Y', lc('yaw')])]
    actions.append(Node(package='duopal_coordination', executable='panel_marker', output='screen'))
    if subprocess.run(['pgrep', '-f', f'{POSE_TOPIC}@'], capture_output=True).returncode != 0:
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            arguments=[f'{POSE_TOPIC}@geometry_msgs/msg/PoseArray[ignition.msgs.Pose_V'],
            remappings=[(POSE_TOPIC, '/glass_panel/pose')]))
    return actions


def generate_launch_description():
    args = [('x', '1.34'), ('y', '0.0'), ('z', '0.755'), ('yaw', '0.0')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
