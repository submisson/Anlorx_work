#!/usr/bin/env python3
"""Delay Autoware's initial-pose request until Gazebo has produced fresh scans.

RViz publishes /initialpose_raw. The Gazebo model plugin optionally teleports the
entity from that message. This node waits for N newer concatenated LiDAR frames,
then republishes the pose on /initialpose for Autoware's Initial Pose Adaptor.
"""
import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import PointCloud2


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class InitialPoseBridge(Node):
    def __init__(self):
        super().__init__("four_ws_initial_pose_bridge")
        self.wait_frames = int(self.declare_parameter("wait_cloud_frames", 2).value)
        if self.wait_frames < 1:
            raise ValueError("wait_cloud_frames must be >= 1")

        self.last_cloud_stamp_ns = 0
        self.pending_pose = None
        self.pending_after_stamp_ns = 0
        self.frames_after_pose = 0

        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/initialpose_raw",
            self.on_initial_pose,
            10,
        )
        self.create_subscription(
            PointCloud2,
            "/sensing/lidar/concatenated/pointcloud",
            self.on_pointcloud,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f"Initial-pose relay ready; waiting for {self.wait_frames} fresh "
            "concatenated LiDAR frames after each RViz pose."
        )

    def on_initial_pose(self, msg):
        if msg.header.frame_id not in ("map", "/map"):
            self.get_logger().error(
                f"Ignoring initial pose with frame_id='{msg.header.frame_id}'; expected 'map'."
            )
            return

        self.pending_pose = copy.deepcopy(msg)
        self.pending_after_stamp_ns = self.last_cloud_stamp_ns
        self.frames_after_pose = 0
        self.get_logger().info(
            "Received RViz pose on /initialpose_raw; waiting for fresh LiDAR "
            "frames before notifying Autoware."
        )

    def on_pointcloud(self, msg):
        cloud_stamp_ns = stamp_ns(msg.header.stamp)
        if cloud_stamp_ns <= 0:
            return
        if cloud_stamp_ns < self.last_cloud_stamp_ns:
            # Gazebo reset: never wait for the old simulation epoch.
            self.pending_pose = None
            self.frames_after_pose = 0
            self.pending_after_stamp_ns = 0
            self.last_cloud_stamp_ns = cloud_stamp_ns
            return
        if cloud_stamp_ns == self.last_cloud_stamp_ns:
            return
        self.last_cloud_stamp_ns = cloud_stamp_ns

        if self.pending_pose is None or cloud_stamp_ns <= self.pending_after_stamp_ns:
            return

        self.frames_after_pose += 1
        if self.frames_after_pose < self.wait_frames:
            return

        pose = self.pending_pose
        pose.header.frame_id = "map"
        pose.header.stamp = msg.header.stamp
        self.publisher.publish(pose)
        self.pending_pose = None
        self.frames_after_pose = 0
        self.get_logger().info(
            f"Published synchronized /initialpose after {self.wait_frames} "
            f"fresh LiDAR frames (stamp={cloud_stamp_ns})."
        )


def main():
    rclpy.init()
    node = InitialPoseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
