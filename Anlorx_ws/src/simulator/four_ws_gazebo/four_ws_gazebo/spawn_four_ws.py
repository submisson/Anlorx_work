"""Spawn once and verify live vehicle plugins if Gazebo reports a duplicate."""
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from anlorx_vehicle_msgs.msg import AnlorxFourWheelStatus
from gazebo_msgs.srv import SpawnEntity
from sensor_msgs.msg import PointCloud2


ENTITY = 'four_ws'
STATUS = '/vehicle/status/four_wheel_status'
CLOUD = '/sensing/lidar/concatenated/pointcloud'
PLUGINS = {STATUS: 'four_ws_drive', CLOUD: 'four_ws_mid360'}


def check_simulator(node):
    # Humble does not expose count_services on every rclpy version.
    if node.count_publishers('/clock') > 1 or (
            hasattr(node, 'count_services') and node.count_services('/spawn_entity') > 1):
        raise RuntimeError('Multiple simulators detected. Use a separate ROS_DOMAIN_ID for each.')


def verify_plugins(node, timeout=20.0):
    first = {}
    live = set()

    def observe(topic, msg):
        if msg.header.frame_id != 'base_link' or (topic == CLOUD and not msg.width):
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp > first.setdefault(topic, stamp):
            live.add(topic)

    node.create_subscription(AnlorxFourWheelStatus, STATUS,
                             lambda msg: observe(STATUS, msg), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, CLOUD,
                             lambda msg: observe(CLOUD, msg), qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(live) != len(PLUGINS):
            continue
        check_simulator(node)
        for topic, expected in PLUGINS.items():
            sources = node.get_publishers_info_by_topic(topic)
            if len(sources) != 1 or sources[0].node_name != expected:
                raise RuntimeError(f'Expected a single publisher {expected} on {topic}')
        return
    raise RuntimeError(f'Cannot verify four_ws, missing live feedback on {sorted(PLUGINS.keys() - live)}')


def spawn(node, pose):
    request = SpawnEntity.Request()
    request.name = ENTITY
    request.xml = node.declare_parameter('robot_description', '').value
    if not request.xml or not all(map(math.isfinite, pose)):
        raise ValueError('Invalid robot description or spawn pose')
    position = request.initial_pose.position
    position.x, position.y, position.z, yaw = pose
    request.initial_pose.orientation.z = math.sin(yaw / 2)
    request.initial_pose.orientation.w = math.cos(yaw / 2)

    client = node.create_client(SpawnEntity, '/spawn_entity')
    if not client.wait_for_service(timeout_sec=120.0):
        raise RuntimeError('Gazebo /spawn_entity service unavailable')
    check_simulator(node)
    if any(node.count_publishers(topic) for topic in PLUGINS):
        raise RuntimeError('Vehicle topics already active before spawn. For an existing four_ws '
                           'simulation use start_simulator:=false or isolate ROS_DOMAIN_ID.')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=120.0)
    if not future.done():
        raise RuntimeError('Timed out waiting for Gazebo spawn response')
    result = future.result()
    if result.success:
        node.get_logger().info(result.status_message)
        return
    if result.status_message.strip() != f'Entity [{ENTITY}] already exists.':
        raise RuntimeError(result.status_message)
    node.get_logger().warning(f'{result.status_message} Checking wheel and LiDAR feedback.')
    verify_plugins(node)
    node.get_logger().info('Verified live four_ws drive and LiDAR plugins. Continuing launch.')


def main():
    rclpy.init()
    node = rclpy.create_node('spawn_four_ws')
    try:
        spawn(node, [float(value) for value in remove_ros_args(sys.argv)[1:]])
    except (RuntimeError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
