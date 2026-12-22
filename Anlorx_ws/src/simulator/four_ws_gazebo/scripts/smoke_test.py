#!/usr/bin/env python3
"""Live check in the supplied empty driving lane, with the wheel input exclusively owned."""
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from anlorx_control_msgs.msg import AnlorxFourWheelCommand
from anlorx_vehicle_msgs.msg import AnlorxFourWheelStatus


class Probe(Node):
    def __init__(self):
        super().__init__('four_ws_sim_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.samples = {}
        self.joints = [f'{kind}_{corner}_joint' for corner in ('FL','FR','RL','RR') for kind in ('steer','wheel')]
        self.pub = self.create_publisher(AnlorxFourWheelCommand, '/vehicle/command/four_wheel_cmd', 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        sensors = {'cloud':(PointCloud2,'/sensing/lidar/concatenated/pointcloud'),
                   'imu':(Imu,'/sensing/imu/imu_data'), 'joints':(JointState,'/joint_states'),
                   'status':(AnlorxFourWheelStatus,'/vehicle/status/four_wheel_status'),
                   'twist':(TwistWithCovarianceStamped,'/sensing/vehicle_velocity_converter/twist_with_covariance')}
        sensors.update({f'l{i}':(PointCloud2,f'/sensing/lidar/l{i}/pointcloud_before_sync') for i in range(1,6)})
        for key,(cls,name) in sensors.items():
            self.create_subscription(cls,name,lambda msg,k=key:self.samples.update({k:msg}),qos_profile_sensor_data)
        self.required = set(sensors)

    def run_until(self, condition, label, command=None, timeout=60.):
        wall_end = time.monotonic()+timeout
        next_send = 0
        while rclpy.ok() and time.monotonic() < wall_end:
            rclpy.spin_once(self,timeout_sec=0.05)
            now = self.get_clock().now().nanoseconds
            if command and now >= next_send:
                self.send(*command)
                next_send = now+50_000_000
            if condition():
                print(f'PASS {label}',flush=True)
                return
        raise RuntimeError(f'{label} timed out; received {sorted(self.samples)}')

    def send(self, angles, speeds):
        cmd = AnlorxFourWheelCommand()
        now = self.get_clock().now()
        cmd.header.frame_id = 'base_link'
        cmd.header.stamp = now.to_msg()
        cmd.valid_until = (now+Duration(seconds=0.25)).to_msg()
        for w,angle,speed in zip((cmd.front_left,cmd.front_right,cmd.rear_left,cmd.rear_right),angles,speeds):
            w.steering_angle_rad, w.drive_velocity_radps = float(angle),float(speed)
        self.pub.publish(cmd)

    def wheel_feedback(self):
        s = self.samples['status']
        return [s.front_left,s.front_right,s.rear_left,s.rear_right]

    def verify(self):
        self.run_until(lambda:self.get_clock().now().nanoseconds>0 and self.required<=self.samples.keys()
                       and self.pub.get_subscription_count()>0, 'clock and ten ROS streams', timeout=120.)
        frames = [f'mid360_l{i}' for i in range(1,6)]+['tamagawa/imu_link','wheel_FL']
        self.run_until(lambda:all(self.tf.can_transform('base_link',f,Time()) for f in frames), 'sensor and wheel TF')
        m = self.samples['cloud']
        expected = [('x',0,PointField.FLOAT32),('y',4,PointField.FLOAT32),('z',8,PointField.FLOAT32),
                    ('intensity',12,PointField.UINT8),('return_type',13,PointField.UINT8),('channel',14,PointField.UINT16)]
        assert m.header.frame_id=='base_link' and m.width>0 and m.row_step==16*m.width and len(m.data)==m.row_step
        assert [(f.name,f.offset,f.datatype) for f in m.fields]==expected
        assert set(self.joints)<=set(self.samples['joints'].name)
        for i in range(1,6):
            raw = self.samples[f'l{i}']
            assert raw.header.frame_id==f'mid360_l{i}' and raw.width>0
        imu = self.samples['imu']
        assert imu.header.frame_id=='tamagawa/imu_link' and math.isfinite(imu.angular_velocity.z)
        print('PASS nonempty five-head returns, merged XYZIRC layout, IMU and eight joints',flush=True)
        if self.count_publishers('/vehicle/command/four_wheel_cmd') != 1:
            raise RuntimeError('Run the motion test with the standalone simulator and this probe as sole wheel publisher')
        # Unique target angles with stopped drives catch swapped corner wiring.
        angles = [0.28,-0.20,-0.31,0.16]
        def angles_ok(targets):
            return all(w.steering_angle_valid and w.healthy and w.ready and
                       abs(w.steering_angle_rad-a)<0.055 for w,a in zip(self.wheel_feedback(),targets))
        self.run_until(lambda:angles_ok(angles), 'four distinct steering setpoints',(angles,[0.]*4))
        self.run_until(lambda:angles_ok([0.]*4),'straighten wheels',([0.]*4,[0.]*4))
        self.run_until(lambda:all(w.drive_velocity_valid and w.drive_velocity_radps>1. for w in self.wheel_feedback())
                       and self.samples['twist'].twist.twist.linear.x>0.13,
                       'four positive wheel speeds and forward body velocity',([0.]*4,[1.7]*4))
        end = self.get_clock().now().nanoseconds
        self.run_until(lambda:self.get_clock().now().nanoseconds-end>500_000_000 and
                       all(abs(w.drive_velocity_radps)<0.15 for w in self.wheel_feedback()) and
                       abs(self.samples['twist'].twist.twist.linear.x)<0.06,
                       'expired command brakes wheels and chassis')

def main():
    rclpy.init()
    probe = Probe()
    try:
        probe.verify()
    finally:
        probe.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
