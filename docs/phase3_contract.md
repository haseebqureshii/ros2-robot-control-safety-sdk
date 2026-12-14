# Phase 3 Contract — Rust Watchdog & Fault Injection

Status: **proposed for v1**. Additive to Phases 1–2.
Scope: a read-only observer. It **modifies no existing package, topic, message, service, or
parameter**. New artefacts live only under `rust_watchdog/`.

Audience: implementers of `watchdog_core` (Rust), the optional `watchdog_node` (rclrs), and
`tools/fault_inject.py`.

---

## 1. Package layout

```
rust_watchdog/
  Cargo.toml              # workspace: members = ["watchdog_core"]; exclude = ["watchdog_node"]
  watchdog_core/          # pure Rust, std only, no ROS, no network, no clock
    src/lib.rs            # re-exports; public API
    src/config.rs         # typed config + validation
    src/metrics.rs        # per-channel counters/intervals/staleness
    src/health.rs         # Health snapshot + residual types
    src/watchdog.rs       # deterministic state machine
  watchdog_node/          # optional, NOT a workspace member (rclrs may be absent)
    Cargo.toml              # depends on watchdog_core, rclrs (optional)
    src/main.rs             # rclrs wiring + JSON serialisation
  tools/fault_inject.py   # standalone rclpy fault injector (not a colcon package)
  README.md
```

Hard rule: `watchdog_core` has **zero non-`std` dependencies** and never reads a clock. All time is
passed in as `now_ns: u64`. This is what makes `cargo test` work offline and deterministically.

`watchdog_node` is excluded from the workspace so `cargo test` never resolves `rclrs`.

---

## 2. Monitored topics and QoS

All subscriptions are **best-effort compatible**: use `SensorDataQoS` equivalent
(`BEST_EFFORT`, `VOLATILE`, `KEEP_LAST`, depth 5). Never `RELIABLE`. The node only subscribes; it
publishes exactly one new topic.

| Channel id | Topic (relative) | Type | Required | Role |
|---|---|---|---|---|
| `imu` | `imu` | `sensor_msgs/msg/Imu` | yes | sensor liveness + gyro/accel residual |
| `odom` | `odom` | `nav_msgs/msg/Odometry` | yes | sensor liveness + velocity residual |
| `safety_status` | `safety_status` | `robot_safety_msgs/msg/SafetyStatus` | no* | safety-state transitions (authoritative) |
| `control_command` | `control_command` | `robot_safety_msgs/msg/ControlCommand` | no* | command residuals + liveness |

`*` Both are expected in a healthy stack, but control may legitimately be down before startup.
Staleness of either counts toward STALL only per §6 (two-channel rule), never alone.

Topic names are relative and remappable. The node resolves them under its namespace.

---

## 3. Core data model (typed contract)

Types are plain structs/enums in `watchdog_core`; all durations are `u64` nanoseconds, all
counters `u64` saturating.

### 3.1 Channel observations

| Type | Fields (name : type) |
|---|---|
| `ImuObs` | `angular_velocity: [f64;3]`, `linear_acceleration: [f64;3]` |
| `OdomObs` | `linear_velocity: [f64;3]`, `angular_rate: [f64;3]` (zero-filled if absent) |
| `SafetyObs` | `state: String`, `state_code: u8`, `limits_active: bool`, `measured_speed: f64`, `commanded_speed: f64` |
| `CommandObs` | `linear: [f64;3]`, `angular: [f64;3]`, `state: String`, `limits_active: bool` |

Non-finite values are **stored and flagged**, never rejected by the core (the upstream stack may
already be latched; the watchdog records it).

### 3.2 `ChannelStats` (one per channel)

| Field | Type | Null when | Meaning |
|---|---|---|---|
| `id` | `ChannelId` | never | enum: `Imu,Odom,SafetyStatus,ControlCommand` |
| `count` | `u64` | never | messages accepted (duplicates count; see §5.3) |
| `first_rx_ns` | `Option<u64>` | before first message | monotonic receive time |
| `last_rx_ns` | `Option<u64>` | before first message | monotonic receive time |
| `age_ns` | `Option<u64>` | before first message | `now - last_rx_ns` at snapshot |
| `last_interval_ns` | `Option<u64>` | <2 messages | receive-to-receive delta |
| `max_interval_ns` | `Option<u64>` | <2 messages | max over current `window_size` |
| `header_regressions` | `u64` | never | header stamps that went backwards / repeated |
| `class` | `ChannelClass` | never | `UNKNOWN,LATE,STALE,FRESH` (§4.2) |

`ChannelClass` is recomputed on every `tick(now_ns)`; it is not stored input.

### 3.3 `SafetySummary`

| Field | Type | Null when | Meaning |
|---|---|---|---|
| `last_state` | `Option<String>` | no `safety_status` yet | last recognized state |
| `last_state_code` | `Option<u8>` | no `safety_status` yet |
| `transitions` | `u64` | never (0) |
| `entered_nominal` / `entered_degraded` / `entered_safe_stop` | `u64` | never (0) |
| `unknown_state_samples` | `u64` | never (0) |
| `last_transition_ns` | `Option<u64>` | no transition observed |
| `time_in_state_ns` | `[u64;3]` | never | index 0/1/2 = NOMINAL/DEGRADED/SAFE_STOP |

Unknown state strings are counted in `unknown_state_samples`, do **not** overwrite `last_state`,
and raise a WARN residual. A `state`/`state_code` mismatch raises a WARN residual (§5).

### 3.4 `ResidualFinding`

| Field | Type | Notes |
|---|---|---|
| `name` | `&'static str` | stable id from §5.2 |
| `severity` | `Warn` or `Stall` | only `non_finite_command` may be `Stall` |
| `since_ns` | `u64` | first tick the condition held continuously |
| `detail` | `String` | bounded length (≤ 256 chars), no allocation in hot path |

Findings are keyed by `name` — at most one live finding per name. The list is empty when none.

### 3.5 `Health`

| Field | Type | Null when |
|---|---|---|
| `schema_version` | `u32` | never (`1`) |
| `stamp_ns` | `u64` | never (wall clock, node-supplied at publish) |
| `monotonic_ns` | `u64` | never (`now_ns`) |
| `uptime_ns` | `u64` | never |
| `overall` | `Overall` | never: `UNKNOWN,OK,WARN,STALL` |
| `stale_condition_since_ns` | `Option<u64>` | condition not active |
| `channels` | `[ChannelStats;4]` | never |
| `safety` | `SafetySummary` | never |
| `residuals` | `Vec<ResidualFinding>` | never (may be empty) |
| `actuation` | `ActuationState` | never (§7) |

---

## 4. Timing model

### 4.1 Clock domains

- **Staleness and intervals use receive time** (`now_ns`, monotonic). This detects a stalled
  publisher even if its header stamps are frozen, zero, or in sim time.
- Header stamps are used **only** to count `header_regressions`; they never drive staleness.
  `use_sim_time` is therefore irrelevant to classification.
- `now_ns` regression (non-monotonic input) is clamped to the previous tick: elapsed is treated as
  `0`, no subtraction underflow, and `clock_regressions` is incremented (node logs once).

### 4.2 Channel class rules

For each channel at `tick(now)`:

1. `count == 0`:
   - `UNKNOWN` while `now - started_ns < startup_grace`;
   - else `STALE` (age = `now - started_ns`).
2. `age >= stale_critical` → `STALE`.
3. `age >= stale_warn` → `LATE`.
4. otherwise → `FRESH`.

`stale_warn < stale_critical`, both `> 0`, validated at construction. Defaults:

| Channel | warn | critical |
|---|---|---|
| imu | 0.25 s | 1.0 s |
| odom | 0.25 s | 1.0 s |
| safety_status | 0.25 s | 1.0 s |
| control_command | 0.25 s | 1.0 s |

The watchdog is a **backstop**; thresholds sit at/above Phase 2's `sensor_timeout` (0.5 s) and
below `sensor_stop_timeout` (1.5 s) so it does not race the primary controller.

---

## 5. Metrics and residuals

### 5.1 Always-on metrics (per channel)

Count, age, last interval, max interval over a bounded window (`window_size`, default 32, fixed
capacity), first/last receive time, header regressions. Emitted in every health snapshot.

### 5.2 Residual checks

Evaluated only while the source channel is `FRESH` or `LATE`; suppressed when source is `STALE`
(never act on stale data). A condition must hold continuously for `hold` before it appears.

| # | name | Condition | Severity | Default params |
|---|---|---|---|---|
| R1 | `non_finite_command` | any NaN/±Inf in command linear/angular | **Stall** | — (immediate) |
| R2 | `command_over_cap` | `norm(linear) > max_linear*(1+tol)` or `norm(angular) > max_angular*(1+tol)` | Warn | `max_linear=1.0 m/s`, `max_angular=2.0 rad/s`, `tol=0.05`, hold `0.5 s` |
| R3 | `command_state_mismatch` | `safety_status.state != control_command.state` | Warn | hold `0.5 s` |
| R4 | `safe_stop_command_nonzero` | state is `SAFE_STOP` and `norm(linear)>eps` or `norm(angular)>eps` | Warn | `eps=0.05`, hold `0.5 s` |
| R5 | `command_tracking_error` | `abs(command.speed - safety.measured_speed) > tol` | Warn | `tol=0.5 m/s`, hold `1.0 s` |
| R6 | `imu_norm_exceeded` | `norm(gyro) > 5.0` or `norm(accel) > 30.0` (observed count in window) | Warn | mirrors Phase 2 limits |
| R7 | `unknown_safety_state` | `state` not in {NOMINAL,DEGRADED,SAFE_STOP} or code/string mismatch | Warn | hold `0 s` |

**Only R1 promotes `overall` to `STALL`.** R2–R7 are WARN-level and appear in the health payload;
they never trigger actuation. "State drift" in the phase brief is R3; "command magnitude vs
expected" is R2; "command vs measured" is R5.

### 5.3 Duplicates and ordering

Receive-time intervals make out-of-order header stamps harmless. Duplicate messages inflate
`count`; this is documented and accepted for v1. Optional header-stamp dedupe is out of scope.

---

## 6. Health classification and alerting

### 6.1 Overall level

Computed on each tick from channel classes and residuals:

| Level | Rule |
|---|---|
| `UNKNOWN` | `uptime < startup_grace` and no channel has `count > 0` |
| `STALL` | the STALL predicate below has held continuously for `confirm_stall_time` |
| `WARN` | not STALL, and any channel is `LATE`/`STALE`, or any Warn residual is live |
| `OK` | otherwise |

**STALL predicate** (any one, continuously true):
- `imu` class is `STALE`; or
- `odom` class is `STALE`; or
- at least **two** channels are `STALE` (covers the control stack itself dying while sensors
  continue); or
- R1 `non_finite_command` is live.

`stale_condition_since_ns` records when the predicate first became true; it resets to `None` the
moment it is false. `confirm_stall_time` default **2.0 s**. Startup: `startup_grace` default **5.0 s**
(exceeded with no samples ⇒ `STALE`, hence STALL after confirm).

### 6.2 Outputs

- **Log**: one-line summary at `summary_period` (default 5 s): overall, per-channel count/age/class,
  safety state, live residual names. Level changes log immediately. WARN/STALL logs are throttled
  to ≤ 1/s so a stuck publisher cannot flood the console.
- **Publish**: `watchdog_health` (`std_msgs/msg/String` carrying the JSON of §6.3) every
  `publish_period` (default 1 s), `SensorDataQoS`-compatible best-effort. No latching.
- Health is published even when `OK` (heartbeat) — absence of `watchdog_health` means the watchdog
  is dead, and is itself interpretable by consumers.

### 6.3 `watchdog_health` JSON schema (v1)

`std_msgs/String.data` is UTF-8 JSON. Additive-only within `schema_version: 1`; consumers must
ignore unknown keys and unknown enum values by degrading to `UNKNOWN`.

| Key | Type | Null | Notes |
|---|---|---|---|
| `schema_version` | integer | no | `1` |
| `stamp_ns` | integer | no | wall-clock ns at publish |
| `monotonic_ns` | integer | no | `now_ns` |
| `uptime_ns` | integer | no | |
| `overall` | string | no | `UNKNOWN\|OK\|WARN\|STALL` |
| `stale_condition_since_ns` | integer | **yes** | null when inactive |
| `channels` | object(4) | no | keys `imu,odom,safety_status,control_command`; unknown missing key ⇒ treat as absent |
| `channels.<id>.count` | integer | no | |
| `channels.<id>.age_ns` | integer | **yes** | null before first msg |
| `channels.<id>.last_interval_ns` | integer | **yes** | null < 2 msgs |
| `channels.<id>.max_interval_ns` | integer | **yes** | null < 2 msgs |
| `channels.<id>.class` | string | no | `UNKNOWN\|LATE\|STALE\|FRESH` |
| `safety.last_state` | string | **yes** | null before first status |
| `safety.transitions` | integer | no | |
| `safety.time_in_state_ns` | object(3) | no | keys `NOMINAL,DEGRADED,SAFE_STOP` |
| `safety.unknown_state_samples` | integer | no | |
| `residuals` | array | no | may be empty |
| `residuals[].name` | string | no | §5.2 id |
| `residuals[].severity` | string | no | `WARN\|STALL` |
| `residuals[].since_ns` | integer | no | |
| `actuation.state` | string | no | `DISABLED\|IDLE\|PENDING\|LATCHED\|UNAVAILABLE` |
| `actuation.attempts` | integer | no | total service calls this run |
| `actuation.last_result` | string | **yes** | `SUCCESS\|FAILED\|TIMEOUT\|ERROR`, null if never attempted |
| `actuation.last_attempt_age_ns` | integer | **yes** | null if never attempted |

All integers are JS-safe only up to 2^53 ns (~104 days uptime); document that consumers must treat
them as 64-bit and not coerce through double precision.

---

## 7. Actuation policy (conservative)

The **only** side effect on the robot is an optional `SetSafetyMode` client call to the existing
service `set_safety_mode` (`robot_safety_msgs/srv/SetSafetyMode`).

| Rule | Value |
|---|---|
| Default | `watchdog.actuation.enabled = false`; node is log/publish only |
| Requested mode | `"SAFE_STOP"` **only**; never `NOMINAL`/`DEGRADED`, never clears a latch |
| Trigger | `overall == STALL` sustained ≥ `confirm_stall_time` |
| Preconditions | `enabled`, service reachable, `attempts < max_attempts` (default 3) for this stall episode, `now - last_attempt >= cooldown` (default 10 s), state not `LATCHED` |
| On success | state `LATCHED`; no further calls until health is `OK` for `rearm_time` (default 30 s), then `IDLE`. Still never clears |
| On failure/timeout | `IDLE` after cooldown; retry bounded by `max_attempts` per episode |
| Service unavailable | state `UNAVAILABLE`, log once, disable actuation for the run |
| Call timeout | `watchdog.actuation.timeout` (default 2.0 s) |

Episode = a STALL predicate transition from false to true. Recovery to `OK` resets the episode
counter but does not re-arm a `LATCHED` state early.

This guarantees the watchdog can only *add* safety (latch a stop), never remove an operator's stop
or a primary controller's latch. If rclrs lacks generated `robot_safety_msgs` service bindings, the
node MUST run with `actuation.state = UNAVAILABLE` rather than fabricate a call.

---

## 8. Fault injection tool

`rust_watchdog/tools/fault_inject.py` — a single rclpy node, run manually, **not** built by colcon.
It subscribes to one topic with best-effort QoS and republishes a transformed stream to a different
topic. It is generic over a small, explicit type set (no plugin system).

### 8.1 CLI

| Flag | Default | Meaning |
|---|---|---|
| `--type` | **required** | one of `imu`, `odom`, `safety_status`, `control_command` |
| `--in-topic` | **required** | source topic |
| `--out-topic` | **required** | sink topic; MUST differ from `--in-topic` |
| `--mode` | `passthrough` | `passthrough\|latency\|drop\|stall\|duplicate\|degraded` |
| `--latency-ms` | `0` | per-message delay (mode `latency`) |
| `--drop-prob` | `0.0` | i.i.d. drop probability in `[0,1]` |
| `--drop-every` | `0` | deterministic drop of every Nth (0 = off) |
| `--stall-after-s` | `0` | stop republishing after N s (0 = off) |
| `--duplicate-count` | `1` | republish each message N times |
| `--degrade-scale` | `0.5` | type-specific scaling factor |
| `--seed` | `0` | RNG seed for reproducible drops |
| `--duration-s` | `0` | auto-exit after N s (0 = until SIGINT) |
| `--max-buffer` | `1000` | bound on the latency queue; overflow drops oldest and counts |
| `--stats-hz` | `1.0` | rate of counters printed to stderr |

Validation: unknown `--type`/`--mode`, `--drop-prob` outside `[0,1]`, negative durations, or
`out_topic == in_topic` ⇒ exit **2** before subscribing.

### 8.2 Type-specific `degraded` behaviour

| Type | Transformation |
|---|---|
| `imu` | scale gyro/accel by `degrade-scale`; optionally inject one NaN sample per 100 |
| `odom` | freeze pose at first sample, zero twist |
| `safety_status` | force `state="DEGRADED"`, `state_code=1`, keep timing |
| `control_command` | scale `linear`/`angular` by `degrade-scale`, keep `state` |

`drop` takes precedence over `latency` when both modes would apply; only one `--mode` is active.
Delayed messages are released from a bounded min-heap ordered by release time, drained by a timer;
`--stall-after-s` stops both forwarding and draining.

Exit codes: `0` normal/duration/SIGINT-clean, `2` bad args, `3` source type mismatch (decoded
message type differs from `--type`).

---

## 9. Build and test

### Rust core (always, offline)

```bash
cd rust_watchdog
cargo fmt --check
cargo clippy -p watchdog_core -- -D warnings
cargo test -p watchdog_core
cargo test -p watchdog_core --release
```

Required core tests (all timestamp-driven, no sleeps):
- startup grace → `UNKNOWN`, then `STALE`, then `STALL` after confirm.
- warn vs critical boundaries (exact equality at threshold).
- interval window: max shrinks only when the max sample ages out.
- duplicate and out-of-order header stamps: counter increments, no panic.
- state transitions: counts, time-in-state accumulation, unknown state handling.
- each residual R1–R7: hold timing, clearing, suppression while source STALE.
- R1 forces STALL even when all channels are FRESH.
- clock regression: no underflow, elapsed clamped to 0.
- config validation rejects `warn >= critical`, zero/NaN thresholds, zero window.
- actuation state machine: triggers once, cooldown, max attempts, `LATCHED` re-arm, disabled.

### ROS node (only when rclrs is available)

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
cargo build --manifest-path rust_watchdog/watchdog_node/Cargo.toml --release
cargo run   --manifest-path rust_watchdog/watchdog_node/Cargo.toml --release -- \
  --ros-args -r imu:=imu -r odom:=odom \
             -p watchdog.actuation.enabled:=false
```

If `rclrs` or generated `robot_safety_msgs` bindings are unavailable, the node target is simply
not built; the core and its tests remain unaffected. This is the documented fallback, not a fork.

### End-to-end smoke (optional)

1. `ros2 run euroc_replay euroc_replay --ros-args -p manifest_path:=...`
2. `ros2 run cpp_control_sdk cpp_control_node`
3. Run `fault_inject.py --type imu --in-topic imu --out-topic imu_delayed --mode stall --stall-after-s 3`
   and remap the watchdog's `imu` to `imu_delayed`.
4. Observe `watchdog_health`: `imu.class` → `STALE`, `overall` → `STALL` after ~2 s, and (if
   enabled) one `set_safety_mode` call.

---

## 10. Failure modes and caveats

| Risk | Behaviour / mitigation |
|---|---|
| Best-effort drops | Counts are lower bounds; a dropped sample is indistinguishable from a stall. Mitigated by debounce (`confirm_stall_time`) and never treating one missing sample as STALL. |
| False STALL under load | Executor/GC/network latency can age all channels. `startup_grace` + confirm window + require STALE (not LATE) before acting. |
| Primary controller already acting | Watchdog thresholds are backstop-level; a second SAFE_STOP request is idempotent but rate-limited. |
| Duplicate watchdog instances | Multiple actors can call the service. Documented: **one** actuating watchdog per graph; others run with `actuation.enabled=false`. |
| rclrs gaps | Missing service/custom-msg support ⇒ `UNAVAILABLE`, log-only. Core tests do not cover rclrs. |
| Clock issues | `use_sim_time` ignored for staleness; receive-time only. Regression clamped, counted. |
| Counter overflow | `u64` saturating adds; ~584 years at 1 GHz. |
| JSON size | Bounded: 4 channels, ≤ 7 residuals, ≤ 256-char detail. Payload stays well under 4 KiB. |
| Injector overload | Bounded latency buffer (`--max-buffer`), drops oldest and counts; the injector is best-effort and can itself lose messages. |
| Unbounded log volume | WARN/STALL logs throttled ≤ 1/s; summary at 5 s. |
| Restart semantics | All counters/state are in-memory; restarts reset to zero and re-enter startup grace. No persistence, no files written. |

---

## 11. Configuration (validated in `watchdog_core`)

All durations `> 0` and finite; `warn < critical`; `confirm_stall_time > 0`; tolerances `>= 0`;
`window_size` in `[2, 1024]`. Invalid ⇒ construction error naming the field (node exits 2).

| Parameter | Default |
|---|---|
| `watchdog.publish_period` | 1.0 s |
| `watchdog.summary_period` | 5.0 s |
| `watchdog.startup_grace` | 5.0 s |
| `watchdog.confirm_stall_time` | 2.0 s |
| `watchdog.window_size` | 32 |
| `watchdog.stale.warn.<channel>` | 0.25 s |
| `watchdog.stale.critical.<channel>` | 1.0 s |
| `watchdog.residual.over_cap.max_linear` / `.max_angular` / `.tol` | 1.0 / 2.0 / 0.05 |
| `watchdog.residual.tracking_tol` | 0.5 m/s |
| `watchdog.residual.hold` | 0.5 s |
| `watchdog.actuation.enabled` | false |
| `watchdog.actuation.service` | `set_safety_mode` |
| `watchdog.actuation.cooldown` | 10.0 s |
| `watchdog.actuation.timeout` | 2.0 s |
| `watchdog.actuation.max_attempts` | 3 |
| `watchdog.actuation.rearm_time` | 30.0 s |

---

## 12. Concurrency, uniqueness, and compatibility

- **Concurrency**: the core is single-threaded, `&mut self`, no interior mutability, no locks. The
  node owns one `Mutex<Watchdog>`; callbacks lock, push one observation, unlock. The tick timer
  locks, computes a snapshot, unlocks, *then* serialises/publishes/logs. Never hold the lock across
  I/O or a service call. One writer per channel.
- **Uniqueness**: one `ChannelStats` per channel id; one live residual per `name`; one health
  message per period. `residuals` ordering is sorted by `name` for stable diffs.
- **Cascades / persistence**: none — no database, no files, no retained history beyond the bounded
  interval window. Deleting a channel is impossible; channels are static.
- **Nullability**: every "not yet observed" value is `null`/`None` in JSON/Rust (§3, §6.3). A
  consumer must not treat null as zero staleness.
- **Backward compatibility**: zero edits to `robot_safety_msgs`, `euroc_replay`,
  `cpp_control_sdk`, existing topics, parameters, or QoS. `watchdog_health` is a new, additive
  topic; the service call is opt-in and one-directional. Existing clients are unaffected.
- **Versioning**: contract `1.0.0`; health `schema_version = 1`. Additive fields/keys are minor;
  changing key names, units (ns), enum meaning, or topic/QoS is major. Unknown enum values must be
  degraded to `UNKNOWN` by consumers, never crash.
- **Multiple namespaces**: run one watchdog per namespace; relative topic/service names make this
  the default.

---

## 13. Out of scope (v1)

Docker, ML/anomaly models, persistence/history, alert sinks other than the topic/log, header-stamp
dedupe, auto-clearing SAFE_STOP, multi-robot aggregation, and any change to existing packages.
