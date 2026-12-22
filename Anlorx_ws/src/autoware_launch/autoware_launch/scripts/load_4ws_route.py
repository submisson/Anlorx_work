#!/usr/bin/env python3
"""Submit a single explicitly selected map-frame route without engaging Autoware."""
import math
from pathlib import Path
import sys
from time import monotonic

from autoware_adapi_v1_msgs.msg import RouteState
from autoware_adapi_v1_msgs.srv import SetRoutePoints
from geometry_msgs.msg import Pose
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml


def pose(values):
    if not isinstance(values, list) or len(values) != 4:
        raise ValueError('Expected [x, y, z, yaw_rad] in map coordinates')
    x, y, z, yaw = map(float, values)
    if not all(math.isfinite(v) for v in (x, y, z, yaw)):
        raise ValueError('Route coordinates must be finite')
    result = Pose()
    result.position.x, result.position.y, result.position.z = x, y, z
    result.orientation.z = math.sin(yaw / 2)
    result.orientation.w = math.cos(yaw / 2)
    return result


def main():
    data = yaml.safe_load(Path(sys.argv[1]).read_text(encoding='utf8'))
    if data.get('frame_id', 'map') != 'map':
        raise ValueError('Expected frame_id map')
    request = SetRoutePoints.Request()
    request.header.frame_id = 'map'
    request.goal = pose(data['goal'])
    request.waypoints = [pose(p) for p in data.get('waypoints', [])]
    request.option.allow_goal_modification = False
    rclpy.init()
    node = rclpy.create_node('load_4ws_route')
    try:
        state = RouteState()

        def update(msg):
            state.state = msg.state

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(RouteState, '/api/routing/state', update, qos)
        client = node.create_client(SetRoutePoints, '/api/routing/set_route_points')
        node.get_logger().info('Waiting for an initialized, empty route')
        timeout = monotonic() + 300
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
            if state.state == RouteState.UNSET and client.service_is_ready():
                break
            if state.state not in (RouteState.UNKNOWN, RouteState.UNSET):
                raise RuntimeError('Routing already active, keeping the existing route')
            if monotonic() >= timeout:
                raise TimeoutError('Routing API did not become ready within 300 seconds')
        if not rclpy.ok():
            return
        request.header.stamp = node.get_clock().now().to_msg()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        if not future.done():
            raise TimeoutError('Route response timed out, check routing state before retrying')
        status = future.result().status
        if not status.success:
            raise RuntimeError('Route rejected: ' + status.message)
        node.get_logger().info('Route accepted')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
