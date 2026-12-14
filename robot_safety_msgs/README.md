# robot_safety_msgs

Message and service definitions for the safety-limited control stack (`cpp_control_sdk`).

## Interfaces

| Type | Name | Purpose |
|------|------|---------|
| `msg/SafetyStatus.msg` | — | Safety state of the control stack: `state`/`state_code` (`NOMINAL=0`, `DEGRADED=1`, `SAFE_STOP=2`), `limits_active`, `reason`, measured and commanded linear speeds. |
| `msg/ControlCommand.msg` | — | Body-frame velocity command: `linear`/`angular` (m/s, rad/s), producing `state`, `limits_active`. |
| `srv/SetSafetyMode.srv` | — | Request a safety-mode change. `SAFE_STOP` latches a stop (always succeeds); `NOMINAL`/`DEGRADED` clear the latch and fail (`success=false`) while a hard violation is active. Response: `success`, `current_state`, `message`. |

Dependencies: `std_msgs`, `geometry_msgs`.

## Build

```bash
colcon build --packages-select robot_safety_msgs
source install/setup.bash
```

## Tests

Lint only (no unit tests for a pure interface package):

```bash
colcon test --packages-select robot_safety_msgs
colcon test-result --verbose
```
