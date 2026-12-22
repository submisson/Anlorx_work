# Time-aligned snapshot of measured wheel states.
# header.stamp: measurement time, not publication time.
# header.frame_id: base_link (body axes used to express wheel angles).
# Publisher must invalidate stale/unavailable wheel feedback.
std_msgs/Header header

anlorx_vehicle_msgs/AnlorxWheelStatus front_left
anlorx_vehicle_msgs/AnlorxWheelStatus front_right
anlorx_vehicle_msgs/AnlorxWheelStatus rear_left
anlorx_vehicle_msgs/AnlorxWheelStatus rear_right
