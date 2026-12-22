#!/usr/bin/env python3
"""Read the two retained maps and both local costmap outputs after localization."""
from functools import partial
from time import monotonic

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy

LOCAL = '/planning/scenario_planning/parking/costmap_generator/'
TOPICS = {
    '/map/global_grid_map': OccupancyGrid,
    '/map/global_costmap': OccupancyGrid,
    LOCAL + 'occupancy_grid': OccupancyGrid,
    LOCAL + 'grid_map': GridMap,
}


def check(node):
    samples = {topic: [] for topic in TOPICS}
    errors = set()
    metadata = {}

    def receive(topic, msg):
        stamp = msg.header.stamp
        samples[topic].append((monotonic(), stamp.sec * 10**9 + stamp.nanosec))
        if msg.header.frame_id != 'map' or not msg.info.resolution > 0:
            errors.add(f'{topic} invalid frame or resolution')
        if isinstance(msg, OccupancyGrid):
            if not msg.data or len(msg.data) != msg.info.width * msg.info.height:
                errors.add(f'{topic} invalid cell count')
            metadata[topic] = (msg.info.width, msg.info.height, msg.info.resolution, msg.info.origin)
        elif 'combined' not in msg.layers or len(msg.layers) != len(msg.data):
            errors.add(f'{topic} missing or invalid grid layers')

    for topic, message_type in TOPICS.items():
        durability = (DurabilityPolicy.VOLATILE if topic.startswith(LOCAL)
                      else DurabilityPolicy.TRANSIENT_LOCAL)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=durability)
        node.create_subscription(message_type, topic, partial(receive, topic), qos)

    deadline = monotonic() + 10.0
    while rclpy.ok() and monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    for topic, series in samples.items():
        publishers = node.get_publishers_info_by_topic(topic)
        detail = f'{topic} publishers={len(publishers)} received={len(series)}'
        if topic.startswith(LOCAL):
            names = [p.node_namespace.rstrip('/') + '/' + p.node_name for p in publishers]
            detail += f' nodes={names}'
            if not publishers:
                errors.add(f'{topic} no publisher, check the V7 startup log and installed packages')
            elif len(publishers) > 1:
                errors.add(f'{topic} multiple publishers')
        if not series:
            if publishers:
                errors.add(f'{topic} publisher present but no samples, check Local costmap logs')
            elif not topic.startswith(LOCAL):
                errors.add(f'{topic} no publisher')
        elif topic.startswith(LOCAL):
            span = series[-1][0] - series[0][0]
            rate = (len(series) - 1) / span if span > 0 else 0.0
            detail += f' rate={rate:.2f} Hz'
            if len(series) > 1:
                gap = max(b[0] - a[0] for a, b in zip(series, series[1:]))
                detail += f' max_gap_ms={gap * 1000:.1f}'
            if span < 5.0 or monotonic() - series[-1][0] > 0.5:
                errors.add(f'{topic} insufficient continuous data')
            if any(b[1] <= a[1] for a, b in zip(series, series[1:])):
                errors.add(f'{topic} non-increasing timestamp')
        if topic in metadata:
            width, height, resolution, _ = metadata[topic]
            detail += f' {width}x{height} resolution={resolution:.3f} m'
        print(detail)
    for topic in ('/map/vector_map', '/perception/obstacle_segmentation/pointcloud',
                  '/perception/object_recognition/objects', '/perception/occupancy_grid_map/map'):
        print(f'input {topic} publishers={node.count_publishers(topic)}')
    if metadata.get('/map/global_grid_map') != metadata.get('/map/global_costmap'):
        errors.add('global grid and costmap geometry differ')
    for error in sorted(errors):
        print(f'ERROR {error}')
    return int(bool(errors))


def main():
    rclpy.init()
    node = rclpy.create_node('check_4ws_maps')
    try:
        return check(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
