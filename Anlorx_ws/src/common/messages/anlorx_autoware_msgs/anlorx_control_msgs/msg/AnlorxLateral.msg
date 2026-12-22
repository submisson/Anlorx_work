# Equivalent bicycle input at the midpoint of the axles (REP-103).
# kappa = tan(virtual_steering_angle_rad) / wheel_base.
# Front and rear axle centres steer at +/- atan(wheel_base * kappa / 2).
# Only the wheel adapter computes the four individual joint angles.
builtin_interfaces/Time stamp
builtin_interfaces/Time control_time
float32 virtual_steering_angle_rad
float32 virtual_steering_rate_radps
