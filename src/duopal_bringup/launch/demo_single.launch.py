import os
import sys

from launch import LaunchDescription

sys.path.append(os.path.dirname(__file__))
from demo import arguments, demo  # noqa: E402


def generate_launch_description():
    return LaunchDescription(arguments() + demo(1, 'duopal_empty.sdf'))
