# Phase 2 Contract — Safety-Limited Control

## Packages

- **robot_safety_msgs** (ament_cmake): `SafetyStatus.msg`, `ControlCommand.msg`, `SetSafetyMode.srv`
- **cpp_control_sdk** (ament_cmake, C++20): core lib + node

## Topics

- **Inputs:** `imu` (`sensor_msgs/Imu`), `odom` (`nav_msgs/Odometry`), QoS SensorDataQoS
- **Outputs:** `safety_status` (`robot_safety_msgs/SafetyStatus`), `control_command` (`robot_safety_msgs/ControlCommand`), QoS SensorDataQoS
- **Frames:** `safety_status` header.frame_id=`odom`; `control_command` header.frame_id=`body`

## Parameters

| Parameter | Default |
|---|---|
| `control_rate_hz` | 50 |
| `sensor_timeout` | 0.5 |
| `sensor_stop_timeout` | 1.5 |
| `degraded_speed` | 1.0 |
| `recover_speed` | 0.8 |
| `safe_stop_speed` | 2.0 |
| `max_angular_rate` | 2.0 |
| `max_gyro_norm` | 5.0 |
| `max_accel_norm` | 30.0 |
| `degraded_hold_time` | 1.0 |
| nominal caps/slews | — |
| degraded caps/slews | — |
| stop decels | — |
| `target_linear_x` | 0.5 |
| `target_angular_z` | 0.0 |

## Threading

MultiThreadedExecutor; two MutuallyExclusive callback groups (subscriptions vs timer/service); mutex-guarded shared state.

## Safety state machine

States: **NOMINAL**, **DEGRADED**, **SAFE_STOP**.

- **Hard violations** (non-finite, overspeed, gyro/accel over limit) latch SAFE_STOP.
- **Sensor staleness** beyond stop timeout → auto-recovering SAFE_STOP.
- **Soft violations** → DEGRADED.
- **Recovery** requires `recover_speed` + hold time.

## Core library

`SafetyStateMachine`, `SlewLimiter`, `ControlPipeline` (pure C++, no ROS). Smooth deceleration in SAFE_STOP.

## Build/test

```bash
colcon build --packages-select robot_safety_msgs cpp_control_sdk
colcon test --packages-select cpp_control_sdk
```

## Failure modes

- Bad params → exit 2
- Service unknown mode → returns `success=false`
- Non-finite sensor data → latches SAFE_STOP
