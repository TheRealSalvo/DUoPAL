"""Room world with both robots at their station-A pre-slots, the panel and the carry nodes."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from duopal_coordination.stations import pre_slot_pose
from duopal_traffic.worlds import world_config

WORLD = 'duopal_room.sdf'
TF = [('tf', '/tf'), ('tf_static', '/tf_static')]


def generate_launch_description():
    share = get_package_share_directory('duopal_bringup')
    config = world_config(WORLD)
    poses = ';'.join(' '.join(f'{v:.4f}' for v in pre_slot_pose(config, 'a', ns))
                     for ns in ('tiago_1', 'tiago_2'))
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': WORLD, 'robots': '2', 'arm_cmd': 'effort', 'nav': 'true',
            'detachable': 'true', 'robot_poses': poses, 'gui': LaunchConfiguration('gui'),
            'camera': LaunchConfiguration('camera')}.items())
    sim_time = [{'use_sim_time': True}]
    nodes = [Node(package='duopal_coordination', executable='fragility_monitor', output='screen',
                  parameters=sim_time),
             Node(package='duopal_coordination', executable='follower_admittance',
                  namespace='tiago_2', output='screen', parameters=sim_time, remappings=TF)]
    args = [('gui', 'false'), ('camera', 'false')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [sim] + nodes)
