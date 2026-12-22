# Exact frame and stamp of the local OccupancyGrid. Never flag unknown or mixed cells.
std_msgs/Header header
string pallet_id
# Sorted row-major indices occupied ONLY by the identified pallet.
uint32[] cells
