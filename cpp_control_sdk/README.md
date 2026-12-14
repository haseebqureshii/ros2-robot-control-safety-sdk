# cpp_control_sdk

Safety-limited body-frame velocity control stack for EuRoC replay. A pure C++ core (C++20, no ROS headers in its public API) — hysteretic safety state machine (`safety_state`), slew/magnitude limiter (`slew_limiter`), control pipeline (`control`) — wrapped by the `cpp_control_node` ROS 2 node.

## Build

```bash
colcon build --packages-select robot_safety_msgs cpp_control_sdk
source install/setup.bash
ros2 run cpp_control_sdk cpp_control_node
```

The node validates parameters at startup and fails fast (exit 2) on invalid values.

## Topics / Service

| Direction | Name | Type | Notes |
|-----------|------|------|-------|
| Subscribe | `imu` | `sensor_msgs/Imu` | SensorDataQoS; non-finite values pass through and are treated as a latching hard violation. |
| Subscribe | `odom` | `nav_msgs/Odometry` | SensorDataQoS; linear speed and angular rate norms. |
| Publish | `safety_status` | `robot_safety_msgs/SafetyStatus` | Every control tick; `frame_id=odom`. |
| Publish | `control_command` | `robot_safety_msgs/ControlCommand` | Every control tick; body-frame, `frame_id=body`. |
| Service | `set_safety_mode` | `robot_safety_msgs/SetSafetyMode` | Latch/clear safe stops; see the srv definition. |

A `MultiThreadedExecutor` drives the control timer and the service from separate callback groups; sensor ages use `std::chrono::steady_clock`.

## Parameters

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `control_rate_hz` | `50.0` | Control loop rate (must be finite and > 0). |
| `target_linear_x` | `0.5` | Body-frame linear velocity target (m/s). |
| `target_angular_z` | `0.0` | Body-frame angular velocity target (rad/s). |
| `safety.degraded_speed` | `1.0` | Speed above which the stack degrades (m/s). |
| `safety.recover_speed` | `0.8` | Speed below which DEGRADED recovers to NOMINAL (m/s). |
| `safety.safe_stop_speed` | `2.0` | Speed triggering a latching safe stop (m/s). |
| `safety.max_angular_rate` | `2.0` | Angular rate limit before degradation (rad/s). |
| `safety.max_gyro_norm` | `5.0` | Gyro norm limit (rad/s). |
| `safety.max_accel_norm` | `30.0` | Accelerometer norm limit (m/s², gravity included). |
| `safety.degraded_hold_time` | `1.0` | Time in DEGRADED before returning to NOMINAL (s). |
| `safety.sensor_timeout` | `0.5` | Sensor age that triggers DEGRADED (s). |
| `safety.sensor_stop_timeout` | `1.5` | Sensor age that triggers safe stop (s). |
| `limits.nominal_linear_cap` / `limits.nominal_angular_cap` | `1.0` / `2.0` | Output caps in NOMINAL (m/s, rad/s). |
| `limits.nominal_linear_slew` / `limits.nominal_angular_slew` | `5.0` / `10.0` | Slew rates in NOMINAL (units/s). |
| `limits.degraded_linear_cap` / `limits.degraded_angular_cap` | `0.5` / `1.0` | Output caps in DEGRADED. |
| `limits.degraded_linear_slew` / `limits.degraded_angular_slew` | `2.5` / `5.0` | Slew rates in DEGRADED. |
| `stop.linear_decel` / `stop.angular_decel` | `2.5` / `5.0` | Ramp-to-zero decelerations in SAFE_STOP. |

All numeric parameters must be finite; the `safety.*` and `limits.*`/`stop.*` values must be ≥ 0.

## Tests

GTest unit tests for the pure core plus lint:

```bash
colcon test --packages-select cpp_control_sdk
colcon test-result --verbose
```

- `test_safety_state` — state machine transitions, hysteresis, latching/clearing.
- `test_slew_limiter` — slew and magnitude limiting.
- `test_control` — end-to-end pipeline behavior.
