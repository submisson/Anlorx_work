#!/usr/bin/env python3

# Copyright 2026 The Autoware Contributors
#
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

import math
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
import launch_testing
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy


@pytest.mark.launch_test
def generate_test_description():
    share = Path(get_package_share_directory("autoware_map_loader"))
    loader = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(share / "launch/grid_map_loader.launch.xml")),
        launch_arguments={
            "grid_map_path": str(share / "examples/grid_map.yaml"),
            "grid_map_loader_param_path": str(share / "test/data/grid_without_lanelet.param.yaml"),
            "replay_static_grid": "true",
        }.items(),
    )
    return LaunchDescription([loader, launch_testing.actions.ReadyToTest()]), {}


class TestGridMapLoader(unittest.TestCase):
    def receive_maps(self, node, durability=DurabilityPolicy.TRANSIENT_LOCAL):
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=durability,
        )
        grids, costs = [], []
        grid_sub = node.create_subscription(OccupancyGrid, "/map/global_grid_map", grids.append, qos)
        cost_sub = node.create_subscription(OccupancyGrid, "/map/global_costmap", costs.append, qos)
        try:
            deadline = time.monotonic() + 10.0
            while (not grids or not costs) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if durability == DurabilityPolicy.VOLATILE:
                # Keep the readers alive for several discovery polls. No periodic rebroadcast.
                deadline = time.monotonic() + 1.6
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                self.assertEqual(len(grids), 1)
                self.assertEqual(len(costs), 1)
        finally:
            node.destroy_subscription(grid_sub)
            node.destroy_subscription(cost_sub)
        self.assertTrue(grids, "Missing global grid map")
        self.assertTrue(costs, "Missing global costmap")
        return grids[0], costs[0]

    def test_late_subscribers_receive_both_maps(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node("test_grid_map_subscriber")
        self.addCleanup(node.destroy_node)
        first_grid, first_cost = self.receive_maps(node)
        # Both messages have been published before this second pair of subscriptions exists.
        grid, cost = self.receive_maps(node)
        self.assertEqual(first_grid, grid)
        self.assertEqual(first_cost, cost)
        self.assertEqual(self.receive_maps(node, DurabilityPolicy.VOLATILE), (grid, cost))
        self.assertEqual(grid.header.frame_id, "map")
        self.assertEqual(grid.header.stamp, grid.info.map_load_time)
        self.assertEqual(grid.header, cost.header)
        self.assertEqual(grid.info, cost.info)
        self.assertEqual((grid.info.width, grid.info.height, grid.info.resolution), (9, 6, 0.25))
        self.assertEqual((grid.info.origin.position.x, grid.info.origin.position.y), (-2.0, 3.0))
        self.assertAlmostEqual(grid.info.origin.orientation.z, math.sin(0.35 / 2))
        self.assertAlmostEqual(grid.info.origin.orientation.w, math.cos(0.35 / 2))

        # The PGM's top row becomes the last OccupancyGrid row.
        expected = [0] * 54
        for x, y in ((2, 1), (6, 3), (6, 4)):
            expected[y * 9 + x] = 100
        for x, y in ((1, 1), (8, 5)):
            expected[y * 9 + x] = -1
        self.assertEqual(list(grid.data), expected)
        self.assertEqual(len(cost.data), len(expected))
        self.assertEqual(cost.data[1 * 9 + 2], 100)
        self.assertEqual(cost.data[1 * 9 + 1], -1)
        self.assertEqual(cost.data[1 * 9 + 3], 58)  # 0.25 m
        self.assertEqual(cost.data[2 * 9 + 3], 41)  # sqrt(2) * 0.25 m
        self.assertEqual(cost.data[1 * 9 + 4], 17)  # 0.50 m
        self.assertEqual(cost.data[5 * 9], 0)


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
