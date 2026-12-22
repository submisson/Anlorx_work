#!/usr/bin/env python3
"""Pure planar kinematics helpers for four independently steered wheels."""

import math


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def wheel_targets(vx, vy, yaw_rate, positions, wheel_radius, max_wheel_speed):
    """Return (steering angle, wheel angular speed) in FL, FR, RL, RR order.

    Wheel velocities come from the rigid-body twist at base_link. The same twist
    therefore produces counter-phase rear steering during ordinary turns and
    tangential wheel directions during an in-place rotation.
    """
    if not all(math.isfinite(v) for v in (vx, vy, yaw_rate, wheel_radius, max_wheel_speed)):
        raise ValueError("kinematic inputs must be finite")
    if wheel_radius <= 0.0 or max_wheel_speed <= 0.0 or len(positions) != 4:
        raise ValueError("invalid wheel geometry or limits")

    targets = []
    for x, y in positions:
        wheel_vx = vx - yaw_rate * y
        wheel_vy = vy + yaw_rate * x
        speed = math.hypot(wheel_vx, wheel_vy)
        if speed < 1e-10:
            angle, signed_speed = 0.0, 0.0
        else:
            angle = math.atan2(wheel_vy, wheel_vx)
            signed_speed = speed / wheel_radius
            # Equivalent steering solution keeps the joint within +/- 90 deg.
            if angle > math.pi / 2.0:
                angle -= math.pi
                signed_speed = -signed_speed
            elif angle < -math.pi / 2.0:
                angle += math.pi
                signed_speed = -signed_speed
        targets.append((angle, signed_speed))

    peak = max(abs(speed) for _, speed in targets)
    scale = min(1.0, max_wheel_speed / peak) if peak > 0.0 else 1.0
    return [(angle, speed * scale) for angle, speed in targets]


def solve_body_twist(wheels, positions):
    """Least-squares body vx, vy and yaw rate from valid wheel feedback.

    Each wheel contributes the two rigid-body equations at its contact point.
    ``wheels`` contains (angle, rad/s, radius) tuples in the same corner order.
    """
    if len(wheels) != 4 or len(positions) != 4:
        raise ValueError("four wheel samples and positions are required")

    normal = [[0.0] * 3 for _ in range(3)]
    rhs = [0.0] * 3
    for (angle, angular_speed, radius), (x, y) in zip(wheels, positions):
        if not all(math.isfinite(v) for v in (angle, angular_speed, radius)) or radius <= 0:
            raise ValueError("wheel feedback must be finite and have positive radius")
        observed = (angular_speed * radius * math.cos(angle),
                    angular_speed * radius * math.sin(angle))
        rows = ((1.0, 0.0, -y), (0.0, 1.0, x))
        for row, value in zip(rows, observed):
            for i in range(3):
                rhs[i] += row[i] * value
                for j in range(3):
                    normal[i][j] += row[i] * row[j]

    # Solve the 3x3 normal equations with pivoted Gaussian elimination.
    matrix = [normal[i] + [rhs[i]] for i in range(3)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda row: abs(matrix[row][col]))
        if abs(matrix[pivot][col]) < 1e-12:
            raise ValueError("wheel geometry does not constrain a planar twist")
        matrix[col], matrix[pivot] = matrix[pivot], matrix[col]
        divisor = matrix[col][col]
        matrix[col] = [v / divisor for v in matrix[col]]
        for row in range(3):
            if row == col:
                continue
            factor = matrix[row][col]
            matrix[row] = [a - factor * b for a, b in zip(matrix[row], matrix[col])]
    return tuple(matrix[i][3] for i in range(3))


def corners(msg):
    return msg.front_left, msg.front_right, msg.rear_left, msg.rear_right


def chassis_feedback(msg, positions, radius, length, max_residual=0.25):
    wheels = []
    for wheel in corners(msg):
        if not (wheel.steering_angle_valid and wheel.drive_velocity_valid and
                wheel.healthy and wheel.ready and wheel.fault_code == 0):
            raise ValueError("wheel unavailable")
        if abs(wheel.steering_angle_rad) > math.pi / 2 + 0.02:
            raise ValueError("invalid wheel angle")
        wheels.append((wheel.steering_angle_rad, wheel.drive_velocity_radps, radius))
    vx, vy, omega = solve_body_twist(wheels, positions)
    # Least-squares fit of the no-side-slip constraints, also valid at rest.
    # During pure rotation the equivalent bicycle angle is undefined.
    num = den = 0.0
    for (angle, speed, r), (x, y) in zip(wheels, positions):
        s, c = math.sin(angle), math.cos(angle)
        if math.hypot(speed*r*c - vx + omega*y, speed*r*s - vy - omega*x) > max_residual:
            raise ValueError("inconsistent wheel velocities")
        arm = x*c + y*s
        num += arm*s
        den += arm*arm
    steering = math.atan(length*num/den) if den > 0.05*length*length else 0.0
    return vx, vy, omega, steering


def control_targets(velocity, steering, rotation, yaw_rate, geometry, speed_limit, measured,
                    crab=False, lateral=0.0):
    positions, length, radius, limit = geometry
    if (len(measured) != 4 or speed_limit <= 0 or
            not all(math.isfinite(v) for v in (velocity, steering, yaw_rate, speed_limit, *measured))):
        raise ValueError("invalid control")
    if not math.isfinite(lateral) or (not crab and lateral != 0.):
        raise ValueError("unexpected lateral command")
    if crab:
        if (rotation or abs(lateral) > 0.13 or abs(velocity) > 0.05 or
                abs(yaw_rate) > 0.09):
            raise ValueError("invalid docking twist")
        if velocity == lateral == yaw_rate == 0.:
            return [(angle, 0.) for angle in measured]
        targets = wheel_targets(velocity, lateral, yaw_rate, positions, radius, speed_limit)
    elif rotation:
        if velocity != 0.0 or abs(yaw_rate) > 0.35:
            raise ValueError("invalid pure yaw command")
        # At zero yaw retain the tangent angles until the vehicle has stopped.
        if yaw_rate == 0.0:
            return [(angle, 0.0) for angle in measured]
        targets = wheel_targets(0., 0., yaw_rate, positions, radius, speed_limit)
    else:
        if yaw_rate != 0.0:
            raise ValueError("ambiguous command")
        k = math.tan(max(-limit, min(limit, steering))) / length
        # Pre-position steering even at zero speed so a stopped MPC can converge.
        unit = wheel_targets(1., 0., k, positions, radius, 1.e6)
        peak = max(abs(speed*velocity) for _, speed in unit)
        scale = speed_limit / max(speed_limit, peak)
        targets = [(angle, speed*velocity*scale) for angle, speed in unit]
    # Align before applying traction. This interlock also handles exiting rotation.
    tolerance = 0.035 if rotation or crab else 0.12
    if any(abs(angle - actual) > tolerance for (angle, _), actual in zip(targets, measured)):
        return [(angle, 0.0) for angle, _ in targets]
    return targets
