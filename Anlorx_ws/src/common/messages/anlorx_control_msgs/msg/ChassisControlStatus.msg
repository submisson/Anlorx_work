# Software command gate state (not an Autoware operation-mode replacement).
# header.stamp: evaluation time; header.frame_id: base_link.
std_msgs/Header header

uint8 STATE_UNKNOWN=0
uint8 STATE_DISABLED=1
uint8 STATE_READY=2
uint8 STATE_ACTIVE=3
uint8 STATE_STOPPING=4
uint8 STATE_FAULT=5
uint8 state

# Source selected by the gate, not the cargo task state.
uint8 SOURCE_NONE=0
uint8 SOURCE_AUTONOMOUS=1
uint8 SOURCE_LOCAL=2
uint8 SOURCE_REMOTE=3
uint8 SOURCE_MRM=4
uint8 SOURCE_EMERGENCY=5
uint8 active_source

# Normal motion authorization; false does not prevent a controlled safety stop.
bool motion_authorized
bool stop_requested
bool emergency_stop_active
bool command_timeout
bool interlock_inhibit

# Gate-specific error code and human-readable diagnostic reason.
uint32 fault_code
string reason
