"""The whole mission: room world, both robots with Nav2 and traffic rules, perception, the formation
stack, the action servers, the mission supervisor and RViz."""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from duopal_mission.verdict import LIMITS
from duopal_traffic.worlds import world_config

TF = [('tf', '/tf'), ('tf_static', '/tf_static')]
ROBOTS = ('tiago_1', 'tiago_2')
# What the report and a replay in RViz need: no camera images or point clouds.
BAG_TOPICS = [
    '/clock', '/tf', '/tf_static', '/mission/state', '/mission/marker', '/glass_panel/pose',
    '/glass_panel/marker', '/panel_monitor/state', '/panel_monitor/marker',
    '/panel_monitor/broken', '/panel_monitor/reason', '/tiago_1/map', '/formation/plan',
    '/formation/global_costmap/published_footprint',
    *(f'/{ns}/{topic}' for ns in ROBOTS for topic in (
        'robot_description', 'joint_states', 'ground_truth', 'scan_front_raw', 'scan_rear_raw',
        'plan', 'perception/panel_markers', 'perception/station_markers'))]


def recorder(share, path):
    return ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--use-sim-time', '-o', path,
             '--qos-profile-overrides-path', os.path.join(share, 'config', 'bag_qos.yaml'),
             *BAG_TOPICS],
        output='screen')


def _setup(context):
    lc = lambda n: context.launch_configurations[n]
    share = get_package_share_directory('duopal_bringup')
    world = lc('world')
    config = world_config(world)
    if not config or 'stations' not in config:
        raise RuntimeError(f'{world}: no station configuration')
    mission = config.get('mission', {'panel_station': 'a', 'from_station': 'a', 'to_station': 'b'})
    stations = {name: lc(name) or mission[name]
                for name in ('panel_station', 'from_station', 'to_station')}
    starts = config.get('start_poses', config['spawn_poses'])
    poses = ';'.join(lc(f'{ns}_pose') or ' '.join(f'{v:.4f}' for v in starts[ns]) for ns in ROBOTS)
    x, y, yaw = config['stations'][stations['panel_station']]

    def include(name, arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)),
            launch_arguments=arguments.items())

    sim = include('sim.launch.py', {
        'world': world, 'robots': '2', 'arm_cmd': 'effort', 'nav': 'true', 'detachable': 'true',
        'camera': 'true', 'navigation_autostart': 'false', 'robot_poses': poses,
        'panel_pose': f'{x} {y} {config["panel_z"]} {yaw}',
        **{n: LaunchConfiguration(n) for n in
           ('gui', 'camera_on_demand', 'enable_r2', 'enable_r5')}})
    formation = include('formation_nav.launch.py', {'autostart': 'false'})

    sim_time = {'use_sim_time': True}
    number = lambda name: ParameterValue(LaunchConfiguration(name), value_type=float)
    truth = ParameterValue(LaunchConfiguration('use_ground_truth'), value_type=bool)
    servers = dict(sim_time, world=world, use_ground_truth=truth)

    def node(package, executable, parameters=(), **kwargs):
        return Node(package=package, executable=executable, output='screen',
                    parameters=[sim_time, *parameters], **kwargs)

    nodes = [
        node('duopal_coordination', 'fragility_monitor', [
            {name: number(name) for name in ('max_f_int', 'max_tilt_deg')}]),
        node('duopal_coordination', 'follower_admittance', namespace='tiago_2', remappings=TF),
        node('duopal_coordination', 'formation_pose', [{'use_ground_truth': truth}]),
        node('duopal_coordination', 'formation_cmd'),
        node('duopal_mission', 'task_server', [servers], remappings=TF),
        node('duopal_mission', 'mission_supervisor', [{
            'from_station': stations['from_station'], 'to_station': stations['to_station'],
            'out': os.path.expanduser(lc('out')),
            'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool),
            'world': world, **{name: number(name) for name in LIMITS}}]),
    ]
    for ns in ROBOTS:
        nodes.append(node('duopal_mission', 'approach_server', [servers], namespace=ns,
                          remappings=TF))
        fail = int(lc('fail_panel_detection')) if ns == ROBOTS[0] else 0
        for executable, extra in (('panel_detector', {'fail_requests': fail}),
                                  ('station_marker_detector', {})):
            nodes.append(node('duopal_perception', executable,
                              [dict(world=world, autostart=False, **extra)], namespace=ns,
                              remappings=TF))
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(share, 'rviz', 'mission.rviz')],
                parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz')))
    if lc('record_bag').lower() == 'true':
        path = lc('bag_path') or os.path.join(lc('out'), time.strftime('bag_%Y%m%d_%H%M%S'))
        nodes.append(recorder(share, os.path.expanduser(path)))
    return [sim, formation, *nodes, rviz]


def generate_launch_description():
    args = [('world', 'duopal_room.sdf'),
            # Empty: from the world's configuration. Poses are 'x y yaw'.
            ('tiago_1_pose', ''), ('tiago_2_pose', ''),
            ('panel_station', ''), ('from_station', ''), ('to_station', ''),
            ('gui', 'true'), ('rviz', 'true'),
            # Cameras render only while a detector asks for frames.
            ('camera_on_demand', 'true'),
            # Debug and evaluation only: true poses instead of perception.
            ('use_ground_truth', 'false'),
            ('enable_r2', 'false'), ('enable_r5', 'false'),
            # False: the mission waits for /mission_supervisor/start.
            ('auto_start', 'true'),
            # Timeline and reports of the mission.
            ('out', '~/duopal_ws/log_run/mission'),
            # Rosbag of the run; empty bag_path: a new folder in out.
            ('record_bag', 'false'), ('bag_path', ''),
            # Test: failed panel detections of tiago_1.
            ('fail_panel_detection', '0'),
            # Limits of the mission verdict in summary.json; max_f_int [N] and max_tilt_deg are also
            # the thresholds of the fragility monitor.
            *((name, str(value)) for name, value in LIMITS.items())]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
