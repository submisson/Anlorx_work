# Signed motion of base_link along body X, measured at the axle midpoint.
# Positive velocity drives forward. ROTATE always has zero translation.
builtin_interfaces/Time stamp
builtin_interfaces/Time control_time
float32 velocity      # m/s
float32 acceleration  # m/s^2
float32 jerk          # m/s^3
