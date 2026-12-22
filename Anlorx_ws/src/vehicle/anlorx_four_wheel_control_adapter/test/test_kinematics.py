import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

spec = importlib.util.spec_from_file_location(
    'four_wheel_kinematics', Path(__file__).resolve().parents[1] / 'scripts' / 'kinematics.py')
kinematics = importlib.util.module_from_spec(spec)
spec.loader.exec_module(kinematics)
chassis_feedback = kinematics.chassis_feedback
control_targets = kinematics.control_targets
solve_body_twist = kinematics.solve_body_twist
wheel_targets = kinematics.wheel_targets
wrap_angle = kinematics.wrap_angle


POSITIONS = ((0.60825, 0.34), (0.60825, -0.34), (-0.60825, 0.34), (-0.60825, -0.34))


def test_counter_phase_steering_and_twist_recovery():
    targets = wheel_targets(1.0, 0.0, 0.35, POSITIONS, 0.175, 8.5714285714)
    assert targets[0][0] > 0.0
    assert targets[2][0] < 0.0
    recovered = solve_body_twist(
        [(angle, speed, 0.175) for angle, speed in targets], POSITIONS)
    assert math.isclose(recovered[0], 1.0, abs_tol=1e-9)
    assert math.isclose(recovered[1], 0.0, abs_tol=1e-9)
    assert math.isclose(recovered[2], 0.35, abs_tol=1e-9)


def test_in_place_rotation_and_speed_scaling():
    targets = wheel_targets(0.0, 0.0, 0.6, POSITIONS, 0.175, 2.0)
    assert all(abs(speed) <= 2.0 for _, speed in targets)
    recovered = solve_body_twist(
        [(angle, speed, 0.175) for angle, speed in targets], POSITIONS)
    assert math.isclose(recovered[0], 0.0, abs_tol=1e-9)
    assert math.isclose(recovered[1], 0.0, abs_tol=1e-9)
    assert math.isclose(recovered[2], 0.6 * min(1.0, 2.0 / max(abs(s) for _, s in
                      wheel_targets(0.0, 0.0, 0.6, POSITIONS, 0.175, 100.0))), abs_tol=1e-9)


GEOMETRY = POSITIONS, 1.2165, 0.175, 0.7


def snapshot(targets):
    return SimpleNamespace(**{
        name: SimpleNamespace(steering_angle_rad=a, drive_velocity_radps=v,
                              healthy=True, ready=True, fault_code=0,
                              steering_angle_valid=True, drive_velocity_valid=True)
        for name, (a, v) in zip(('front_left', 'front_right', 'rear_left', 'rear_right'), targets)
    })


def test_signed_ackermann_round_trip():
    for speed in (-0.8, 0., 0.8):
        for steer in (-0.7, -0.1, 0., 0.3, 0.7):
            args = (speed, steer, False, 0., GEOMETRY, 8.571428)
            angles = [a for a, _ in control_targets(*args, [0.] * 4)]
            wheels = control_targets(*args, angles)
            vx, vy, yaw, delta = chassis_feedback(snapshot(wheels), POSITIONS, 0.175, 1.2165)
            assert math.isclose(delta, steer, abs_tol=1e-9)
            assert math.isclose(vx, speed, abs_tol=1e-9)
            assert abs(vy) < 1e-9
            assert math.isclose(yaw, speed*math.tan(steer)/1.2165, abs_tol=1e-9)


def test_rotation_waits_for_alignment():
    for omega in (-0.30, 0.30):
        args = (0., 0., True, omega, GEOMETRY, 8.571428)
        alignment = control_targets(*args, [0.]*4)
        assert all(speed == 0. for _, speed in alignment)
        targets = control_targets(*args, [a for a, _ in alignment])
        vx, vy, w, delta = chassis_feedback(snapshot(targets), POSITIONS, 0.175, 1.2165)
        assert abs(vx)+abs(vy)+abs(delta) < 1e-9
        assert math.isclose(w, omega, abs_tol=1e-9)
        assert targets[0][1] * targets[1][1] < 0.


def test_bad_feedback_and_invalid_control():
    def rejects(func, *args):
        try:
            func(*args)
        except ValueError:
            return
        raise AssertionError('invalid input accepted')
    for field, value in (('healthy', False), ('ready', False), ('fault_code', 1),
                         ('drive_velocity_valid', False), ('steering_angle_valid', False),
                         ('drive_velocity_radps', math.nan), ('steering_angle_rad', math.inf),
                         ('drive_velocity_radps', 7.)):
        msg = snapshot([(0., 0.)]*4)
        setattr(msg.rear_right, field, value)
        rejects(chassis_feedback, msg, POSITIONS, 0.175, 1.2165)
    for v, spin, rate in ((math.nan, False, 0.), (0., False, 0.1), (1., True, 0.1),
                          (0., True, 1.), (0., True, math.nan)):
        rejects(control_targets, v, 0., spin, rate, GEOMETRY, 8.57, [0.]*4)


def test_wrap():
    assert math.isclose(wrap_angle(math.radians(-358)), math.radians(2), abs_tol=1e-12)


def test_zero_yaw_keeps_steering_until_stopped():
    measured = [-1.06, 1.06, 1.06, -1.06]
    assert control_targets(0., 0., True, 0., GEOMETRY, 8.57, measured) == [
        (a, 0.) for a in measured]


def test_speed_saturation_preserves_turn_radius():
    for velocity in (-3., 3.):
        args = (velocity, -0.5, False, 0., GEOMETRY, 8.57)
        aligned = [a for a, _ in control_targets(*args, [0.] * 4)]
        targets = control_targets(*args, aligned)
        assert math.isclose(max(abs(s) for a, s in targets), 8.57)
        vx, vy, omega, angle = chassis_feedback(snapshot(targets), POSITIONS, 0.175, 1.2165)
        assert vx * velocity > 0.
        assert abs(vy) < 1.e-9
        assert math.isclose(angle, -0.5)
        assert math.isclose(omega / vx, math.tan(-0.5) / 1.2165)
