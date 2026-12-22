"""Read-only ROS 2 check for the RSHELIOS and real_4ws point clouds."""

from collections import Counter
from functools import partial
import math
import struct
import time


RAW = '/sensing/lidar/top/points_raw'
NATIVE = '/sensing/lidar/top/points_xyzirt'
MERGED = '/sensing/lidar/concatenated/pointcloud'
XYZ = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)]
XYZIRC = XYZ + [('intensity', 12, 2), ('return_type', 13, 2), ('channel', 14, 4)]
XYZIRT = XYZ + [('intensity', 12, 7), ('ring', 16, 4), ('timestamp', 18, 8)]


def check_layout(topic, msg):
    fields = [(f.name, f.offset, f.datatype) for f in msg.fields]
    expected, step = (XYZIRT, 26) if topic == NATIVE else (XYZIRC, 16)
    if fields != expected or any(f.count != 1 for f in msg.fields):
        raise ValueError(f'{topic} 字段不符 {fields}')
    if (msg.point_step != step or msg.row_step != msg.width * step or
            len(msg.data) != msg.height * msg.row_step or not msg.data):
        raise ValueError(f'{topic} 点宽、行宽或数据长度异常')


def compare(raw, native):
    if (raw.header.frame_id != native.header.frame_id or raw.is_bigendian != native.is_bigendian
            or raw.width * raw.height != native.width * native.height):
        raise ValueError('两路点云的坐标系、字节序或点数不一致')
    order = '>' if raw.is_bigendian else '<'
    points = struct.iter_unpack(order + '12sBBH', raw.data)
    original = struct.iter_unpack(order + '12sfHd', native.data)
    returns = Counter()
    channels = set()
    for i, ((xyz, intensity, echo, channel), (position, strength, ring, stamp)) in enumerate(
            zip(points, original)):
        if xyz != position or intensity != strength or channel != ring:
            raise ValueError(f'点 {i} 的坐标、强度或线号与 XYZIRT 不一致')
        if not all(map(math.isfinite, struct.unpack(order + 'fff', xyz))):
            continue
        if channel >= 32 or echo > 7 or not math.isfinite(stamp) or stamp <= 0:
            raise ValueError(f'点 {i} 的线号、回波编号或逐点时间异常')
        returns[echo] += 1
        channels.add(channel)
    if not returns:
        raise ValueError('整帧没有有效点')
    print(f'坐标、强度和线号逐点一致，有效点 {sum(returns.values())}，'
          f'有效线数 {len(channels)}，回波编号统计 {dict(returns)}')
    if set(returns) == {0}:
        print('所有有效点的回波类别均未知，请核对 DIFOP 模式。最近单回波没有对应枚举。')


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2

    rclpy.init()
    node = rclpy.create_node('check_rshelios_xyzirc')
    pending = {RAW: {}, NATIVE: {}}
    seen = set()
    matched = False

    def receive(topic, msg):
        nonlocal matched
        check_layout(topic, msg)
        if topic == MERGED and topic not in seen:
            print(f'{topic} 符合 PointXYZIRC，每点 16 字节')
        seen.add(topic)
        if topic == MERGED or matched:
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == (0, 0):
            raise ValueError('雷达帧时间为零')
        queue = pending[topic]
        queue[stamp] = msg
        if len(queue) > 5:
            del queue[next(iter(queue))]
        if stamp in pending[RAW] and stamp in pending[NATIVE]:
            compare(pending[RAW][stamp], pending[NATIVE][stamp])
            matched = True

    try:
        for topic in (RAW, NATIVE, MERGED):
            node.create_subscription(PointCloud2, topic, partial(receive, topic),
                                     qos_profile_sensor_data)
        deadline = time.monotonic() + 15
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
            if matched and MERGED in seen:
                return
        missing = {RAW, NATIVE, MERGED} - seen
        raise SystemExit(f'没有收到 {sorted(missing)}' if missing else '两路雷达点云未匹配到相同时间戳')
    except ValueError as error:
        raise SystemExit(str(error)) from error
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
