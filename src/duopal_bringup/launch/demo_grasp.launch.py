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


def released(action):
    return isinstance(action, Node) and action.node_executable == 'panel_release'


def generate_launch_description():
    test = Node(package='duopal_coordination', executable='single_grasp_test', output='screen')
    auto = RegisterEventHandler(
        OnProcessExit(target_action=released,
                      on_exit=lambda event, _: [TimerAction(period=3.0, actions=[test])]
                      if event.returncode == 0 else []),
        condition=IfCondition(LaunchConfiguration('auto')))
    return LaunchDescription(
        arguments() + [DeclareLaunchArgument('auto', default_value='false'), auto]
        + demo(1, 'duopal_carry_test.sdf', detachable='true'))
