"""Slow integration test: the whole mission in the room, headless, on ground truth.

It passes when the mission ends in DONE and summary.json reports success. It takes about half an
hour and needs no other simulation running.
"""
import json
import os
import subprocess
import tempfile
import time
import unittest

import launch_testing.actions
import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

OUT = tempfile.mkdtemp(prefix='duopal_mission_')
# Wall-clock limit of the mission [s].
TIMEOUT = 5000.0


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(get_package_share_directory('duopal_bringup'), 'launch',
                               'duopal.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'gui': 'false', 'rviz': 'false', 'use_ground_truth': 'true',
                              'out': OUT}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMission(unittest.TestCase):

    def test_mission_succeeds(self):
        summary = os.path.join(OUT, 'summary.json')
        end = time.monotonic() + TIMEOUT
        while not os.path.exists(summary):
            self.assertLess(time.monotonic(), end, f'no {summary} after {TIMEOUT:.0f} s')
            time.sleep(5.0)
        with open(summary) as f:
            result = json.load(f)
        self.assertEqual(result['final_state'], 'DONE', result['reason'])
        self.assertTrue(result['success'], f'failed: {result["failed"]}')


@launch_testing.post_shutdown_test()
class TestCleanup(unittest.TestCase):

    def test_stop_simulation(self):
        # Gazebo and the nodes that outlive the launch. Stopping them while the mission test still
        # runs would end the launch under it.
        subprocess.run(['ros2', 'run', 'duopal_bringup', 'stop_sim.sh'], check=False,
                       stdout=subprocess.DEVNULL)
