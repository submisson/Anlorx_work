# Dynamic application-level motion envelope at base_link.
# Can be supplied by load/fork supervision, navigation or docking policy.
# All limits are finite NONNEGATIVE magnitudes; zero prohibits that direction.
# The gate must reject invalid, expired or wrong-frame envelopes.
std_msgs/Header header
builtin_interfaces/Time valid_until

# False is a motion inhibit, regardless of the numeric limits.
bool motion_permitted

# Directional body velocity limits [m/s].
float32 max_forward_velocity_mps
float32 max_reverse_velocity_mps
float32 max_left_velocity_mps
float32 max_right_velocity_mps

# Directional yaw-rate limits [rad/s].
float32 max_ccw_yaw_rate_radps
float32 max_cw_yaw_rate_radps

# Normal command-shaping bounds on absolute body twist derivatives.
# These do not limit independent emergency braking or safety-stop functions.
float32 max_longitudinal_acceleration_mps2
float32 max_lateral_acceleration_mps2
float32 max_yaw_acceleration_radps2
