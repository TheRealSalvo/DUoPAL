import os
import sys

from launch import LaunchDescription

sys.path.append(os.path.dirname(__file__))
from demo import DUAL_POSES, arguments, demo  # noqa: E402


def generate_launch_description():
    return LaunchDescription(arguments(camera='false') + demo(2, 'duopal_empty.sdf', robot_poses=DUAL_POSES))
