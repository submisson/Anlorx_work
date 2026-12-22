"""One owner for four-wheel commands and reconstructed vehicle reports."""
from collections import deque
import math

from rclpy.node import Node
from rclpy.time import Time
from anlorx_control_msgs.msg import AnlorxControl, AnlorxFourWheelCommand
from anlorx_vehicle_msgs.msg import AnlorxFourWheelStatus
from autoware_vehicle_msgs.msg import ControlModeReport, GearReport, SteeringReport, VelocityReport
from geometry_msgs.msg import TwistWithCovarianceStamped
from tier4_vehicle_msgs.msg import VehicleEmergencyStamped
from .kinematics import chassis_feedback, control_targets, corners

CMD = '/control/command/'
REPORT = '/vehicle/status/'
TTL = 200_000_000
# Gazebo delivers 50 Hz joint samples and its 100 Hz /clock on separate topics.
# Buffer a short lead in simulation only. Never use a sample before its stamp.
SIM_FEEDBACK_LEAD = 50_000_000


def ns(stamp):
    return Time.from_msg(stamp).nanoseconds


class FourWheelAdapter(Node):
    def __init__(self, name='four_wheel_adapter', geometry=None, simulation=False):
        super().__init__(name)
        self.simulation = simulation
        self.stock = self.declare_parameter('stock_control', True).value
        if geometry is None:
            length = self.declare_parameter('wheel_base', 1.2165).value
            tread = self.declare_parameter('wheel_tread', 0.68).value
            if not math.isfinite(tread) or tread <= 0.0:
                raise ValueError("wheel_tread must be positive")
            radius = self.declare_parameter('wheel_radius', 0.175).value
            limit = self.declare_parameter('max_steer_angle', 0.7).value
            xy = [(i*length/2, j*tread/2) for i in (1, -1) for j in (1, -1)]
            geometry = xy, length, radius, limit
        self.geometry = geometry
        self.speed_limit = self.declare_parameter('max_wheel_radps', 8.571428).value
        xy, length, radius, limit = geometry
        if (len(xy) != 4 or not 0 < limit < math.pi/2 or
                not all(math.isfinite(x) and x > 0 for x in (length, radius, self.speed_limit)) or
                not all(math.isfinite(x) and x != 0 for pair in xy for x in pair)):
            raise ValueError("invalid wheel geometry")
        self.mode = ControlModeReport.MANUAL
        self.gear = GearReport.PARK
        self.emergency = True
        self.last_now = self.last_control = self.last_feedback = 0
        self.feedback_queue = deque(maxlen=5)
        self.last_feedback_rx = 0
        self.latest_feedback_stamp = 0
        self.next_feedback_check = 0
        self.last_mode = self.last_gear = self.last_emergency = 0
        self.last_sent = -1
        self.previous = self.measured = None
        self.pending_stop = False
        self.moving = False
        self.spinning = False
        self.crabbing = False
        self.velocity = self.create_publisher(VelocityReport, REPORT+'velocity_status', 5)
        self.steering = self.create_publisher(SteeringReport, REPORT+'steering_status', 5)
        self.twist = self.create_publisher(TwistWithCovarianceStamped, REPORT+'wheel_twist', 5)
        self.create_subscription(AnlorxFourWheelStatus, REPORT+'four_wheel_status', self.on_feedback, 5)
        if self.stock:
            self.wheels = self.create_publisher(AnlorxFourWheelCommand, '/vehicle/command/four_wheel_cmd', 1)
            self.create_subscription(AnlorxControl, CMD+'control_cmd', self.on_control, 1)
            self.create_subscription(VehicleEmergencyStamped, CMD+'emergency_cmd', self.on_emergency, 5)
            if not simulation:
                self.create_subscription(ControlModeReport, REPORT+'control_mode', self.on_mode_report, 5)
                self.create_subscription(GearReport, REPORT+'gear_status', self.on_gear_report, 5)
        if self.stock or self.simulation:
            self.create_timer(0.01, self.watchdog)

    def on_mode_report(self, msg):
        self.mode, self.last_mode = msg.mode, ns(msg.stamp)
        if self.mode != ControlModeReport.AUTONOMOUS:
            self.stop()

    def on_gear_report(self, msg):
        if self.gear != msg.report:
            self.stop()
        self.gear, self.last_gear = msg.report, ns(msg.stamp)

    def on_emergency(self, msg):
        stamp = ns(msg.stamp)
        if stamp > self.last_emergency or msg.emergency:
            self.emergency = msg.emergency
            self.last_emergency = max(stamp, self.last_emergency)
        if self.emergency:
            self.stop()

    def check_clock(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_now:
            self.pending_stop = True
            self.measured = None
            self.feedback_queue.clear()
            self.last_feedback_rx = self.next_feedback_check = 0
            if self.last_now - now <= 500_000_000:
                return 0
            self.last_control = self.last_feedback = self.last_emergency = 0
            self.latest_feedback_stamp = 0
            self.last_mode = self.last_gear = 0
            self.spinning = False
            self.crabbing = False
            self.last_sent = -1
            self.mode, self.gear = ControlModeReport.MANUAL, GearReport.PARK
            self.emergency = True
        self.last_now = now
        return now

    def permitted(self, now):
        stamps = [self.last_control, self.last_feedback, self.last_emergency]
        if not self.simulation:
            stamps.extend((self.last_mode, self.last_gear))
        return (self.measured is not None and not self.emergency and
                self.mode == ControlModeReport.AUTONOMOUS and
                self.gear in (GearReport.DRIVE, GearReport.REVERSE) and
                all(stamp > 0 and 0 <= now-stamp < TTL for stamp in stamps))

    def on_feedback(self, msg):
        now = self.check_clock()
        self.last_feedback_rx = now
        stamp = ns(msg.header.stamp)
        try:
            if msg.header.frame_id != 'base_link':
                raise ValueError('invalid wheel reference frame')
            if now <= 0 or stamp <= self.latest_feedback_stamp or now-stamp >= TTL:
                raise ValueError('clock not ready, stale or out-of-order feedback')
            if stamp > now and (not self.simulation or stamp-now > SIM_FEEDBACK_LEAD):
                raise ValueError('feedback ahead of clock')
            # A dropped or faulty sample cannot be replayed to clear a stop.
            self.latest_feedback_stamp = stamp
            # A fault must stop the vehicle even if the sample precedes its /clock tick.
            xy, length, radius, _ = self.geometry
            state = chassis_feedback(msg, xy, radius, length)
        except ValueError as exc:
            self.reject_feedback(str(exc), stamp, now)
            return
        if stamp > now:
            self.get_logger().info(
                f'4WS feedback ahead of /clock by {(stamp-now)/1e6:.1f} ms, waiting for clock',
                once=True)
        self.feedback_queue.append((stamp, msg, state))
        self.publish_due_feedback(now)

    def reject_feedback(self, reason, stamp, now):
        self.feedback_queue.clear()
        self.measured = None
        self.stop()
        if self.simulation:
            self.get_logger().warning(
                f'Rejected /vehicle/status/four_wheel_status ({reason}), '
                f'stamp={stamp} ns, clock={now} ns', throttle_duration_sec=3.0)

    def publish_due_feedback(self, now):
        if not self.feedback_queue or self.feedback_queue[0][0] > now:
            return
        # After a delayed clock tick only publish the newest due measurement.
        while len(self.feedback_queue) > 1 and self.feedback_queue[1][0] <= now:
            self.feedback_queue.popleft()
        stamp, msg, state = self.feedback_queue.popleft()
        if now-stamp >= TTL:
            self.reject_feedback('expired while waiting for /clock', stamp, now)
            return
        vx, vy, omega, angle = state
        limit = self.geometry[3]
        if self.simulation and not self.last_feedback:
            self.get_logger().info('4WS feedback ready, publishing velocity_status and steering_status')
        self.last_feedback = stamp
        self.measured = [w.steering_angle_rad for w in corners(msg)]
        self.body_speed = math.hypot(vx, vy)
        self.yaw_speed = abs(omega)
        if self.spinning and (self.body_speed > 0.01 or self.yaw_speed > 0.4):
            self.stop()
        velocity = VelocityReport()
        velocity.header = msg.header
        velocity.longitudinal_velocity, velocity.lateral_velocity, velocity.heading_rate = vx, vy, omega
        self.velocity.publish(velocity)
        steering = SteeringReport()
        steering.stamp = msg.header.stamp
        steering.steering_tire_angle = max(-limit, min(limit, angle))
        self.steering.publish(steering)
        twist = TwistWithCovarianceStamped()
        twist.header = msg.header
        twist.twist.twist.linear.x, twist.twist.twist.linear.y = vx, vy
        twist.twist.twist.angular.z = omega
        for i, variance in enumerate((0.01, 0.01, 1.e6, 1.e6, 1.e6, 0.01)):
            twist.twist.covariance[7*i] = variance
        self.twist.publish(twist)

    def on_control(self, msg):
        now = self.check_clock()
        stamp = ns(msg.stamp)
        fields = (msg.longitudinal.velocity, msg.lateral.virtual_steering_angle_rad,
                  msg.mode, msg.yaw_rate_radps, msg.lateral_velocity_mps)
        if stamp == self.last_control and self.previous == fields:
            return  # Replay cannot renew validity.
        if stamp <= self.last_control or not 0 <= now-stamp < TTL:
            self.stop()
            return
        self.last_control, self.previous = stamp, fields
        v, steering, mode, rate, lateral = fields
        crab = mode == msg.CRAB
        if (not self.permitted(now) or self.pending_stop or
                (mode == msg.ROTATE and (self.gear != GearReport.DRIVE or
                                         self.body_speed > 0.01 or self.yaw_speed > 0.4)) or
                (self.spinning != (mode == msg.ROTATE) and self.yaw_speed > 0.01) or
                (self.crabbing != crab and (self.body_speed > 0.01 or self.yaw_speed > 0.01)) or
                (crab and self.gear != GearReport.DRIVE) or
                mode not in (msg.ACKERMANN, msg.ROTATE, msg.CRAB) or
                (not crab and self.gear == GearReport.DRIVE and v < 0.) or
                (self.gear == GearReport.REVERSE and v > 0.)):
            self.stop()
            return
        try:
            targets = control_targets(v, steering, mode == msg.ROTATE, rate, self.geometry,
                                      self.speed_limit, self.measured, crab, lateral)
        except ValueError:
            self.stop()
            return
        oldest = min(stamp, self.last_feedback, self.last_emergency)
        if not self.simulation:
            oldest = min(oldest, self.last_mode, self.last_gear)
        self.spinning = mode == msg.ROTATE
        self.crabbing = crab
        self.send(now, targets, oldest + TTL)

    def send(self, now, targets, deadline):
        if now <= 0 or now <= self.last_sent:
            return
        self.last_sent = now
        self.pending_stop = False
        out = AnlorxFourWheelCommand()
        out.header.frame_id = 'base_link'
        out.header.stamp = Time(nanoseconds=now).to_msg()
        out.control_time = out.header.stamp
        out.valid_until = Time(nanoseconds=deadline).to_msg()
        for wheel, (angle, speed) in zip(corners(out), targets):
            wheel.steering_angle_rad, wheel.drive_velocity_radps = angle, speed
        self.wheels.publish(out)
        self.moving = any(speed != 0. for _, speed in targets)

    def stop(self):
        if not self.stock:
            return
        now = self.check_clock()
        self.pending_stop = True
        self.send(now, [(angle, 0.) for angle in (self.measured or [0.]*4)], now+TTL)

    def watchdog(self):
        now = self.check_clock()
        if self.simulation:
            self.publish_due_feedback(now)
            if now >= self.next_feedback_check and now-self.last_feedback_rx >= 1_000_000_000:
                self.next_feedback_check = now + 3_000_000_000
                topic = REPORT+'four_wheel_status'
                self.get_logger().warning(
                    f'No 4WS feedback on {topic} for 1 s, publishers={self.count_publishers(topic)}')
        if self.pending_stop or (self.moving and not self.permitted(now)):
            self.stop()
