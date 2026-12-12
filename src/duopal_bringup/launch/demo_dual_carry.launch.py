import math
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.append(os.path.dirname(__file__))
from demo import arguments, demo  # noqa: E402

# Carry pose #2: bases at (-1.247, 0.30) and (1.247, -0.30) from the panel centre (1.34, 0).
CARRY_POSES = f'0.093 0.3 0;2.587 -0.3 {math.pi}'
CARRY_ARM = '0.161 0.681 -1.435 1.723 1.446 0.278 0.811'
TF = [('tf', '/tf'), ('tf_static', '/tf_static')]


def generate_launch_description():
    sim_time = [{'use_sim_time': True}]
    nodes = [Node(package='duopal_coordination', executable='fragility_monitor', output='screen',
                  parameters=sim_time),
             Node(package='duopal_coordination', executable='follower_admittance',
                  namespace='tiago_2', output='screen', parameters=sim_time, remappings=TF)]
    nodes += [Node(package='duopal_coordination', executable='cmd_gate', namespace=ns,
                   output='screen', parameters=sim_time) for ns in ('tiago_1', 'tiago_2')]

    test = Node(package='duopal_coordination', executable='dual_carry_test', output='screen')
    pending = [2]

    def released(event, context):
        pending[0] -= event.returncode == 0
        return [TimerAction(period=3.0, actions=[test])] if pending[0] == 0 else []

    def is_release(action):
        return isinstance(action, Node) and action.node_executable == 'panel_release'

    auto = RegisterEventHandler(OnProcessExit(target_action=is_release, on_exit=released),
                                condition=IfCondition(LaunchConfiguration('auto')))
    return LaunchDescription(
        arguments(camera='false')
        + [DeclareLaunchArgument('auto', default_value='true'), auto,
           DeclareLaunchArgument('state_rate', default_value='100')]
        + demo(2, 'duopal_carry_test.sdf', detachable='true', robot_poses=CARRY_POSES,
               arm_pose=CARRY_ARM) + nodes)
