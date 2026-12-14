# Safety state of the control stack, published on 'safety_status' by cpp_control_sdk.

std_msgs/Header header

# Human-readable state name: "NOMINAL", "DEGRADED", or "SAFE_STOP".
string state

# Numeric state code; equals the matching constant below.
uint8 state_code

# True while the safety layer is actively clipping or slew-limiting the output command.
bool limits_active

# Reason for the current state. Empty while NOMINAL.
string reason

# Latest measured linear speed (m/s), from odometry.
float64 measured_speed

# Latest commanded linear speed (m/s), after safety limiting.
float64 commanded_speed

uint8 NOMINAL=0
uint8 DEGRADED=1
uint8 SAFE_STOP=2
