"""Room world with both robots at their station-A pre-slots, the panel and the carry nodes."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from duopal_coordination.stations import pre_slot_pose
from duopal_traffic.worlds import world_config

TF = [('tf', '/tf'), ('tf_static', '/tf_static')]


def _setup(context):
    world = context.launch_configurations['world']
    share = get_package_share_directory('duopal_bringup')
    config = world_config(world)
    poses = ';'.join(' '.join(f'{v:.4f}' for v in pre_slot_pose(config, 'a', ns))
                     for ns in ('tiago_1', 'tiago_2'))
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': world, 'robots': '2', 'arm_cmd': 'effort', 'nav': 'true',
            'detachable': 'true', 'robot_poses': poses, 'gui': LaunchConfiguration('gui'),
            'camera': LaunchConfiguration('camera'),
            'camera_on_demand': LaunchConfiguration('camera_on_demand'),
            'panel_pose': LaunchConfiguration('panel_pose')}.items())
    sim_time = [{'use_sim_time': True}]
    nodes = [Node(package='duopal_coordination', executable='fragility_monitor', output='screen',
                  parameters=sim_time),
             Node(package='duopal_coordination', executable='follower_admittance',
                  namespace='tiago_2', output='screen', parameters=sim_time, remappings=TF)]
    truth = ParameterValue(LaunchConfiguration('use_ground_truth'), value_type=bool)
    nodes += [Node(package='duopal_coordination', executable='formation_pose', output='screen',
                   parameters=[{'use_ground_truth': truth}]),
              Node(package='duopal_coordination', executable='formation_cmd', output='screen')]
    perception = UnlessCondition(LaunchConfiguration('use_ground_truth'))
    nodes += [Node(package='duopal_perception', executable=executable, namespace=ns,
                   output='screen', parameters=sim_time + [{'world': world}], remappings=TF,
                   condition=perception)
              for ns in ('tiago_1', 'tiago_2')
              for executable in ('panel_detector', 'station_marker_detector')]
    return [sim] + nodes


def generate_launch_description():
    args = [('gui', 'false'), ('camera', 'true'), ('use_ground_truth', 'false'),
            ('camera_on_demand', 'true'),
            ('world', 'duopal_room.sdf'),
            # x y z yaw of the panel; empty: on stand A.
            ('panel_pose', '')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
