# Measured state of one independent steering/drive wheel.
# Steering angle is measured from body +X toward body +Y (CCW positive).
# Positive drive velocity rolls along the direction of the steering angle.
# Angles are in radians; drive velocity is at the wheel, not the motor shaft.
float32 steering_angle_rad
float32 drive_velocity_radps

# False by default: do not interpret invalid numeric fields as zero motion.
bool steering_angle_valid
bool drive_velocity_valid

# True only when the wheel is ready and no known fault inhibits motion.
bool healthy
bool ready

# Vendor-specific fault code. Zero means no reported fault, not proof of health.
uint32 fault_code
