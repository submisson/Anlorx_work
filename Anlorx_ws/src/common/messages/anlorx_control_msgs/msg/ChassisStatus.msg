# Optional consolidated measured chassis state; not a commanded twist.
# header.stamp: measurement time; header.frame_id: base_link.
std_msgs/Header header

# Planar body twist at the frame origin: vx, vy [m/s], wz [rad/s].
# Covariance order: vx, vy, vz, wx, wy, wz (6 x 6, row-major).
# Unobserved dimensions must not be treated as zero-variance measurements.
geometry_msgs/TwistWithCovariance twist
bool twist_valid
bool covariance_valid

# Standstill is confirmed from all planar motion and available wheel feedback.
# True is permitted only with fresh, valid evidence.
bool standstill_confirmed

# Physical brake feedback, not a brake request.
bool brake_state_valid
bool parking_brake_engaged

# Chassis hardware readiness, independent of software command authorization.
bool drive_ready
bool fault
uint32 fault_code
