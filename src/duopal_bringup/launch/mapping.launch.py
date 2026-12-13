"""SLAM run of tiago_1; drive it with `ros2 run duopal_teleop drive_route --world <world>`."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from duopal_description.urdf_tools import ARM_TUCK
from duopal_traffic.worlds import world_config


def _setup(context):
    share = get_package_share_directory('duopal_bringup')
    world = LaunchConfiguration('world').perform(context)
    config = world_config(world)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': world, 'gui': LaunchConfiguration('gui'), 'camera': 'false',
            'arm_cmd': 'effort', 'world_tf': 'false', 'state_rate': '100',
            'robot_poses': ' '.join(str(v) for v in config['mapping_start']),
            'arm_pose': ' '.join(str(v) for v in ARM_TUCK)}.items())
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                output='screen', parameters=[os.path.join(share, 'config', 'slam.yaml')])
    return [sim, slam]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('gui', default_value='false'),
                              DeclareLaunchArgument('world', default_value='duopal_room.sdf'),
                              OpaqueFunction(function=_setup)])
