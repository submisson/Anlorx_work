# Mission planner owns the active task. Target yaw points INTO the pallet pockets.
std_msgs/Header header
unique_identifier_msgs/UUID uuid
uint8 INACTIVE=0
uint8 GRID=1
uint8 PICK=2
uint8 DROP=3
uint8 kind
geometry_msgs/Pose target
# Entry and exit poses along the routed road centreline, empty in grid-only operation.
geometry_msgs/Pose[] road
geometry_msgs/Pose[] via
float64 fork_height_m
string pallet_id
