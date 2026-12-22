#!/usr/bin/env python3
"""Exercise the Gazebo vehicle using timed AnlorxFourWheelCommand messages."""
import argparse
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from anlorx_control_msgs.msg import AnlorxFourWheelCommand
from anlorx_vehicle_msgs.msg import AnlorxFourWheelStatus


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('straight','reverse','crab','sideways','spin'))
    parser.add_argument('--duration', type=float, default=3.)
    args = parser.parse_args(remove_ros_args()[1:])
    if not math.isfinite(args.duration) or not 0 < args.duration <= 60:
        parser.error('duration must be in (0, 60] seconds of simulation time')
    rclpy.init()
    node = Node('four_ws_drive_demo', parameter_overrides=[Parameter('use_sim_time',value=True)])
    pub = node.create_publisher(AnlorxFourWheelCommand, '/vehicle/command/four_wheel_cmd', 1)
    measured = []
    def read(msg):
        measured[:] = [msg.front_left,msg.front_right,msg.rear_left,msg.rear_right]
    node.create_subscription(AnlorxFourWheelStatus, '/vehicle/status/four_wheel_status', read, 5)
    # Tangential headings for positive yaw using the equivalent signed-speed solution inside +/-pi/2.
    a = math.atan2(0.60825,0.343)
    targets = {'straight':([0.]*4,[2.]*4), 'reverse':([0.]*4,[-2.]*4),
               'crab':([0.45]*4,[2.]*4), 'sideways':([math.pi/2]*4,[2.]*4),
               'spin':([-a,a,a,-a],[-2.,2.,-2.,2.])}
    angles,speeds = targets[args.mode]
    def publish(now, scale):
        cmd = AnlorxFourWheelCommand()
        cmd.header.stamp, cmd.header.frame_id = now.to_msg(), 'base_link'
        cmd.valid_until = (now+Duration(seconds=0.25)).to_msg()
        for w,angle,speed in zip((cmd.front_left,cmd.front_right,cmd.rear_left,cmd.rear_right),angles,speeds):
            w.steering_angle_rad, w.drive_velocity_radps = angle,speed*scale
        pub.publish(cmd)
    try:
        start = time.monotonic()
        end = None
        next_send = 0
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.04)
            now = node.get_clock().now()
            if time.monotonic()-start > max(120., 20*args.duration):
                raise RuntimeError('Timed out waiting for simulation clock or wheel alignment')
            if not measured or not pub.get_subscription_count() or now.nanoseconds<next_send:
                continue
            if node.count_publishers('/vehicle/command/four_wheel_cmd') != 1:
                raise RuntimeError('Another wheel command publisher is active')
            next_send = now.nanoseconds+50_000_000
            aligned = all(w.ready and w.steering_angle_valid and abs(w.steering_angle_rad-t)<0.06
                          for w,t in zip(measured,angles))
            if aligned and end is None:
                end = now.nanoseconds+int(args.duration*1e9)
            if end is not None and now.nanoseconds>=end:
                publish(now,0.)
                break
            publish(now,1. if aligned else 0.)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    main()
