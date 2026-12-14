# Body-frame velocity command produced by the safety-limited control stack,
# published on 'control_command' by cpp_control_sdk.

std_msgs/Header header

# Target linear velocity in the body frame (m/s).
geometry_msgs/Vector3 linear

# Target angular velocity in the body frame (rad/s).
geometry_msgs/Vector3 angular

# State the command was produced in: "NOMINAL", "DEGRADED", or "SAFE_STOP".
string state

# True while the safety layer is actively clipping or slew-limiting this command.
bool limits_active
