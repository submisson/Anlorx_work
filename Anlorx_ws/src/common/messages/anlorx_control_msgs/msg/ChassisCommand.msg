# ChassisCommand.msg

std_msgs/Header header

builtin_interfaces/Time control_time
builtin_interfaces/Time valid_until

# Desired body twist
# linear.x  : longitudinal velocity (m/s)
# linear.y  : lateral velocity (m/s)
# angular.z : yaw rate (rad/s)

geometry_msgs/Twist twist

# Optional body twist derivative
bool acceleration_valid
geometry_msgs/Accel acceleration
