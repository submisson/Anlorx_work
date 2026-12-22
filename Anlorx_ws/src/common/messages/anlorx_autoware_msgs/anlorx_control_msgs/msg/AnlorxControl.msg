# One authoritative motion representation per mode. REP-103, base_link at axle midpoint.
builtin_interfaces/Time stamp
builtin_interfaces/Time control_time
# ACKERMANN: signed body velocity and equivalent bicycle steering delta.
# curvature = tan(delta) / wheel_base. Physical center angles are +/- atan(tan(delta)/2).
anlorx_control_msgs/AnlorxLateral lateral
anlorx_control_msgs/AnlorxLongitudinal longitudinal

uint8 ACKERMANN=0
uint8 ROTATE=1
uint8 CRAB=2
uint8 mode
# ROTATE: pure yaw at zero linear velocity. Positive is counterclockwise.
float32 yaw_rate_radps
# CRAB: measured at the axle midpoint, positive to the left. Allows fine vx and yaw trim.
float32 lateral_velocity_mps
# Only a stationary fork operation may request this authorization. A stop clears it at the gate.
uint8 FORK_DISABLED=0
uint8 FORK_ENABLE=1
uint8 fork_request
