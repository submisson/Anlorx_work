#!/usr/bin/env python3
"""Manual, offline ROS 2 type-support smoke test after colcon build.

Does not initialize a node, create a publisher, or send motion commands.
"""
import unittest

from rclpy.serialization import deserialize_message, serialize_message

from anlorx_control_msgs.msg import (
    ChassisCommand,
    ChassisControlStatus,
    ChassisMotionLimits,
    ChassisStatus,
    FourWheelCommand,
    FourWheelStatus,
    WheelCommand,
    WheelStatus,
)


class TestInterfaces(unittest.TestCase):
    def roundtrip(self, message):
        return deserialize_message(serialize_message(message), type(message))

    def test_all_message_types(self):
        for cls in (
            ChassisCommand, WheelCommand, FourWheelCommand, WheelStatus,
            FourWheelStatus, ChassisStatus, ChassisMotionLimits,
            ChassisControlStatus,
        ):
            with self.subTest(message=cls.__name__):
                message = cls()
                self.assertEqual(self.roundtrip(message), message)

    def test_planar_twist(self):
        # Serialization example only; not a motion command sent to a vehicle.
        message = ChassisCommand()
        message.header.frame_id = 'base_link'
        message.header.stamp.sec = 1
        message.control_time.sec = 1
        message.valid_until.sec = 2
        message.twist.linear.x = 0.0
        message.twist.linear.y = -0.125
        message.twist.angular.z = 0.25
        self.assertEqual(self.roundtrip(message), message)

    def test_four_independent_wheels(self):
        command = FourWheelCommand()
        status = FourWheelStatus()
        for i, name in enumerate(('front_left', 'front_right', 'rear_left', 'rear_right')):
            wheel = getattr(command, name)
            wheel.steering_angle_rad = (i - 1) * 0.25
            wheel.drive_velocity_radps = (1 if i % 2 == 0 else -1) * 2.0
            feedback = getattr(status, name)
            feedback.steering_angle_rad = wheel.steering_angle_rad
            feedback.drive_velocity_radps = wheel.drive_velocity_radps
            feedback.steering_angle_valid = True
            feedback.drive_velocity_valid = True
            feedback.healthy = True
            feedback.ready = True
        self.assertEqual(self.roundtrip(command), command)
        self.assertEqual(self.roundtrip(status), status)

    def test_conservative_status_defaults(self):
        self.assertFalse(WheelStatus().healthy)
        self.assertFalse(WheelStatus().steering_angle_valid)
        self.assertFalse(WheelStatus().drive_velocity_valid)
        self.assertFalse(ChassisStatus().standstill_confirmed)
        self.assertFalse(ChassisStatus().drive_ready)
        self.assertFalse(ChassisStatus().covariance_valid)
        self.assertFalse(ChassisMotionLimits().motion_permitted)
        status = ChassisControlStatus()
        self.assertEqual(status.state, status.STATE_UNKNOWN)
        self.assertEqual(status.active_source, status.SOURCE_NONE)
        self.assertFalse(status.motion_authorized)


if __name__ == '__main__':
    unittest.main()
