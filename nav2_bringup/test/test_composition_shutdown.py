# Copyright 2026 JetRover contributors
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Check that a populated Nav2 container exits normally on shutdown."""

import os
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from composition_interfaces.srv import ListNodes
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy


@launch_testing.parametrize('autostart', [False, True])
def generate_test_description(autostart):
    """Start the stock bringup in a private namespace without robot hardware."""
    namespace = f'nav2_shutdown_test_{os.getpid()}_{int(autostart)}'
    share = Path(get_package_share_directory('nav2_bringup'))
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'bringup_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': 'True',
            'map': str(share / 'maps' / 'turtlebot3_world.yaml'),
            'use_composition': 'True',
            'autostart': str(autostart),
        }.items())
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()]), {
        'namespace': namespace, 'autostart': autostart,
    }


class TestComposition(unittest.TestCase):
    """Wait for both sets of components before triggering shutdown."""

    def test_components_loaded(self, namespace, autostart, proc_output):
        """Verify the managers were loaded into the same container."""
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('check_components', namespace=namespace)
        self.addCleanup(node.destroy_node)
        client = node.create_client(ListNodes, 'nav2_container/_container/list_nodes')
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        # Both launch files load their lifecycle manager last.
        expected = {
            f'/{namespace}/lifecycle_manager_navigation',
            f'/{namespace}/lifecycle_manager_localization',
        }
        deadline = time.monotonic() + 30
        loaded = set()
        while time.monotonic() < deadline:
            future = client.call_async(ListNodes.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            self.assertTrue(future.done())
            loaded = set(future.result().full_node_names)
            if expected <= loaded:
                if autostart:
                    # Interrupt activation while no odometry transform is available.
                    proc_output.assertWaitFor('Timed out waiting for transform', timeout=25)
                return
            time.sleep(0.1)
        self.fail(f'Missing composed nodes: {expected - loaded}')


@launch_testing.post_shutdown_test()
class TestContainerExit(unittest.TestCase):
    """Check the actual exit status of the container."""

    def test_clean_exit(self, proc_info, proc_output):
        """Reject termination by a signal or a nonzero exit code."""
        # A successful launch alone can hide a container killed by SIGKILL.
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0])
        # A late cleanup can publish to an invalid context even when the process exits 0.
        output = b''.join(event.text for event in proc_output)
        self.assertNotIn(b"publisher's context is invalid", output)
        self.assertNotIn(b'CRITICAL FAILURE: SERVER', output)
