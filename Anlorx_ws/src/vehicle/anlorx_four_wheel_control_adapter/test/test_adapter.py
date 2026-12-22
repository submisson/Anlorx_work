"""Exercise adapter callbacks without a ROS installation or a running vehicle."""
import importlib
from pathlib import Path
import sys
from types import SimpleNamespace as Record
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


class Time:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    @classmethod
    def from_msg(cls, msg):
        return cls(msg)

    def to_msg(self):
        return self.nanoseconds


class Node:
    def __init__(self, name):
        self.clock = Time(1_000_000_000)

    def get_clock(self):
        return Record(now=lambda: self.clock)

    def declare_parameter(self, name, default):
        return Record(value=default)

    def create_publisher(self, cls, topic, qos):
        data = []
        return Record(publish=data.append, data=data)

    def create_timer(self, *args):
        pass

    def create_subscription(self, *args):
        pass


def wheel_msg():
    def wheel():
        return Record(steering_angle_valid=True, drive_velocity_valid=True, ready=True,
                      healthy=True, fault_code=0, steering_angle_rad=0., drive_velocity_radps=0.)
    return Record(header=Record(frame_id='base_link'), front_left=wheel(), front_right=wheel(),
                  rear_left=wheel(), rear_right=wheel())


def new_adapter():
    def twist_msg():
        return Record(twist=Record(covariance=[0.]*36, twist=Record(linear=Record(), angular=Record())))
    modules = {
        'rclpy.node': Record(Node=Node), 'rclpy.time': Record(Time=Time),
        'anlorx_control_msgs.msg': Record(AnlorxControl=Record, AnlorxFourWheelCommand=wheel_msg),
        'anlorx_vehicle_msgs.msg': Record(AnlorxFourWheelStatus=Record),
        'autoware_vehicle_msgs.msg': Record(
            ControlModeReport=Record(MANUAL=0, AUTONOMOUS=1),
            GearReport=Record(PARK=0, DRIVE=1, REVERSE=2),
            SteeringReport=Record, VelocityReport=Record),
        'geometry_msgs.msg': Record(TwistWithCovarianceStamped=twist_msg),
        'tier4_vehicle_msgs.msg': Record(VehicleEmergencyStamped=Record),
    }
    with patch.dict(sys.modules, modules), patch.object(sys, 'path', [str(ROOT)] + sys.path):
        adapter = importlib.import_module('scripts.adapter').FourWheelAdapter()
    now = adapter.clock.nanoseconds
    adapter.on_mode_report(Record(stamp=now, mode=1))
    adapter.on_gear_report(Record(stamp=now, report=1))
    adapter.on_emergency(Record(stamp=now, emergency=False))
    status = wheel_msg()
    status.header.stamp = now
    adapter.on_feedback(status)
    adapter.clock.nanoseconds += 20_000_000
    return adapter


def drive(adapter, velocity=0.5):
    cmd = Record(stamp=adapter.clock.nanoseconds, longitudinal=Record(velocity=velocity),
                 lateral=Record(virtual_steering_angle_rad=0.), ACKERMANN=0, ROTATE=1, CRAB=2, lateral_velocity_mps=0.,
                 mode=0, yaw_rate_radps=0.)
    adapter.on_control(cmd)
    return cmd


def test_replay_and_feedback_timeout():
    adapter = new_adapter()
    cmd = drive(adapter)
    assert adapter.moving
    last = adapter.wheels.data[-1]
    assert last.valid_until == 1_200_000_000
    adapter.clock.nanoseconds += 40_000_000
    adapter.on_control(cmd)
    assert adapter.wheels.data[-1] is last
    adapter.clock.nanoseconds = last.valid_until
    adapter.watchdog()
    assert not adapter.moving
    assert adapter.wheels.data[-1].front_left.drive_velocity_radps == 0.


def test_manual_gear_fault_and_emergency():
    for event in ('manual', 'park', 'fault', 'emergency'):
        adapter = new_adapter()
        drive(adapter)
        assert adapter.moving
        adapter.clock.nanoseconds += 10_000_000
        now = adapter.clock.nanoseconds
        if event == 'manual':
            adapter.on_mode_report(Record(stamp=now, mode=0))
        elif event == 'park':
            adapter.on_gear_report(Record(stamp=now, report=0))
        elif event == 'fault':
            status = wheel_msg()
            status.header.stamp = now
            status.rear_left.healthy = False
            adapter.on_feedback(status)
            assert len(adapter.velocity.data) == 1
        else:
            adapter.on_emergency(Record(stamp=now, emergency=True))
        assert not adapter.moving
        adapter.clock.nanoseconds += 20_000_000
        drive(adapter)
        assert not adapter.moving


def test_clock_reset_and_same_stamp_stop():
    adapter = new_adapter()
    cmd = drive(adapter)
    cmd.longitudinal.velocity = 0.
    adapter.on_control(cmd)
    assert adapter.pending_stop
    adapter.clock.nanoseconds += 1
    adapter.watchdog()
    assert not adapter.moving
    adapter.clock.nanoseconds = 50_000_000
    adapter.watchdog()
    assert adapter.mode == 0 and adapter.gear == 0
    drive(adapter)
    assert not adapter.moving


def test_reverse_needs_reverse_gear():
    adapter = new_adapter()
    drive(adapter, -0.5)
    assert not adapter.moving
    adapter.clock.nanoseconds += 20_000_000
    adapter.on_gear_report(Record(stamp=adapter.clock.nanoseconds, report=2))
    adapter.clock.nanoseconds += 20_000_000
    drive(adapter, -0.5)
    assert adapter.wheels.data[-1].rear_left.drive_velocity_radps < 0.


def test_spin_feedback_and_return_to_drive():
    adapter = new_adapter()
    spin = Record(stamp=adapter.clock.nanoseconds, longitudinal=Record(velocity=0.),
                  lateral=Record(virtual_steering_angle_rad=0.), ACKERMANN=0, ROTATE=1, CRAB=2, lateral_velocity_mps=0.,
                  mode=1, yaw_rate_radps=-0.25)
    adapter.on_control(spin)
    align = adapter.wheels.data[-1]
    assert align.front_left.steering_angle_rad < -1.0
    assert not adapter.moving

    def feedback(command):
        adapter.clock.nanoseconds += 10_000_000
        command.header.stamp = adapter.clock.nanoseconds
        adapter.on_feedback(command)
        adapter.clock.nanoseconds += 10_000_000

    feedback(align)
    spin.stamp = adapter.clock.nanoseconds
    adapter.on_control(spin)
    turn = adapter.wheels.data[-1]
    assert turn.front_left.drive_velocity_radps > 0. > turn.front_right.drive_velocity_radps
    feedback(turn)
    report = adapter.velocity.data[-1]
    assert abs(report.longitudinal_velocity) < 1.e-6
    assert abs(report.lateral_velocity) < 1.e-6
    assert abs(report.heading_rate + 0.25) < 1.e-6
    assert abs(adapter.steering.data[-1].steering_tire_angle) < 1.e-6
    assert abs(adapter.twist.data[-1].twist.twist.angular.z + 0.25) < 1.e-6
    drive(adapter)
    assert not adapter.moving
    assert adapter.wheels.data[-1].front_left.steering_angle_rad < -1.0
    feedback(adapter.wheels.data[-1])
    drive(adapter)
    assert not adapter.moving
    assert adapter.wheels.data[-1].front_left.steering_angle_rad == 0.
    feedback(adapter.wheels.data[-1])
    drive(adapter)
    assert adapter.moving


def test_reverse_gear_rejects_in_place_rotation():
    adapter = new_adapter()
    adapter.on_gear_report(Record(stamp=adapter.clock.nanoseconds, report=2))
    adapter.clock.nanoseconds += 10_000_000
    adapter.on_control(Record(
        stamp=adapter.clock.nanoseconds, longitudinal=Record(velocity=0.),
        lateral=Record(virtual_steering_angle_rad=0.), ACKERMANN=0, ROTATE=1, CRAB=2, lateral_velocity_mps=0.,
        mode=1, yaw_rate_radps=0.2))
    assert not adapter.moving
    assert adapter.wheels.data[-1].front_left.steering_angle_rad == 0.


def test_crab_gear_alignment_feedback_and_exit():
    adapter = new_adapter()
    cmd = Record(stamp=adapter.clock.nanoseconds, longitudinal=Record(velocity=-0.01),
                 lateral=Record(virtual_steering_angle_rad=0.), ACKERMANN=0, ROTATE=1,
                 CRAB=2, mode=2, yaw_rate_radps=0.022, lateral_velocity_mps=-0.075)

    def feedback():
        adapter.clock.nanoseconds += 10_000_000
        wheels = adapter.wheels.data[-1]
        wheels.header.stamp = adapter.clock.nanoseconds
        adapter.on_feedback(wheels)
        adapter.clock.nanoseconds += 10_000_000
        cmd.stamp = adapter.clock.nanoseconds

    adapter.on_control(cmd)
    assert not adapter.moving
    feedback()
    adapter.on_control(cmd)
    assert adapter.moving
    feedback()
    report = adapter.velocity.data[-1]
    assert abs(report.longitudinal_velocity + 0.01) < 1.e-6
    assert abs(report.lateral_velocity + 0.075) < 1.e-6
    assert abs(report.heading_rate - 0.022) < 1.e-6
    drive(adapter)
    assert not adapter.moving
    feedback()
    adapter.on_gear_report(Record(stamp=adapter.clock.nanoseconds, report=2))
    adapter.clock.nanoseconds += 10_000_000
    cmd.stamp = adapter.clock.nanoseconds
    adapter.on_control(cmd)
    assert not adapter.moving
    assert not adapter.wheels.data[-1].rear_right.drive_velocity_radps
