# `euroc_replay` — Data & Topic Contract

Status: **frozen for v1**. Any change here is a contract change (see §12).
Audience: implementers of the ROS 2 Python package `euroc_replay`, and consumers of its topics.

---

## 1. Scope

`euroc_replay` is a single ROS 2 node that reads a EuRoC Machine Hall sequence described by a
local manifest JSON and republishes two of its artifacts as ROS 2 messages, paced to wall-clock
time:

| Artifact | Topic | Type |
| --- | --- | --- |
| `imu0/data.csv` | `imu` | `sensor_msgs/msg/Imu` |
| `state_groundtruth_estimate0/data.csv` | `odom` | `nav_msgs/msg/Odometry` |

Component name: node `euroc_replay`. Both topics are **relative** names, so they resolve under the
node namespace and are remappable. No other topics, services, actions, parameters, or TF
transforms are produced.

---

## 2. Parameters

The node declares exactly these three parameters. No others.

| Name | Type | Required | Default | Validation |
| --- | --- | --- | --- | --- |
| `manifest_path` | `string` | **yes** | *(none — no default)* | Must be a non-blank string after trimming. Empty/blank/unset ⇒ fatal (§10, exit 2). |
| `sequence_name` | `string` | no | `"MH_01_easy"` | Exact, case-sensitive key under `sequences`. Unknown ⇒ fatal (exit 2). |
| `playback_rate` | `double` | no | `1.0` | Must satisfy `> 0` and be finite. Otherwise **clamp to `1.0` and log a WARN**; execution continues. |

Rules:

- `manifest_path` is never defaulted or inferred. A relative value is resolved against the node's
  working directory (normal OS semantics), **not** against the package share directory.
- `playback_rate` validation accepts `1e-3 … 1e6`; rejected values are `<= 0`, `NaN`, `+inf`,
  `-inf`. The warning text must name the received value and the substituted `1.0`.
- Undeclared parameters supplied by the user are not read; ROS 2's default undeclared-parameter
  behaviour (log/warn and ignore) applies.
- Parameters are read once at startup. Changing them at runtime is not supported; a restart is
  required.

---

## 3. Manifest resolution

`manifest_path` is a JSON document. Resolution is a fixed, single path lookup — no fallbacks,
no globbing, no directory walking:

1. Parse JSON. Failure ⇒ fatal (exit 2).
2. `sequences` must be an object containing key `sequence_name`.
3. Inside that entry, read `artifacts["imu0/data.csv"].path` and
   `artifacts["state_groundtruth_estimate0/data.csv"].path`. Both keys are **literal** strings,
   including the `0` suffixes.
4. Each resolved `path` must be a string and must point to an existing readable regular file
   (`os.path.isfile`). A missing key, a `null` value, a non-string, or a missing file is fatal
   (exit 2).
5. If a `path` is absolute, use it verbatim. If it is relative, resolve it against the directory
   containing `manifest_path`.
6. All other manifest content — `generated_at_utc`, `data_root`, `extract_root`, `extractions`,
   `sequence_root`, `mav0_dir`, `cam0_image_count`, `size_bytes`, `header`,
   `row_count_including_header`, and every other artifact — is **informational and ignored**.
   It must never be relied on for correctness, and extra/missing keys there must not affect
   startup.

Consequence: the two artifacts are the only inputs. `cam0`, `cam1`, `leica0`, `body.yaml`, and all
`*/sensor.yaml` files are out of scope for v1.

---

## 4. Topics and QoS

| Topic (relative) | Message type | QoS |
| --- | --- | --- |
| `imu` | `sensor_msgs/msg/Imu` | `SensorDataQoS` |
| `odom` | `nav_msgs/msg/Odometry` | `SensorDataQoS` |

`SensorDataQoS` is used exactly as provided by `rclpy.qos.SensorDataQoS()` — do not hand-roll an
equivalent and do not override any policy. For reference only, that preset expands to:
reliability `BEST_EFFORT`, durability `VOLATILE`, history `KEEP_LAST`, depth `5`.

Implications consumers must accept:

- Delivery is best-effort: late subscribers and slow subscribers **will** drop messages. There is
  no replay/retry and no transient-local caching of the last message.
- Subscribing with `RELIABLE` alone is incompatible; use `SensorDataQoS` or a compatible
  best-effort profile.
- Publisher depth 5 is per-topic; it is not a queue that couples the two streams.

---

## 5. Message field mapping

Both CSVs are read as rows of `,`-separated fields. Column indices below are **0-based** after
splitting. Field counts are exact; a row with any other count is malformed (§8, §10).

### 5.1 `sensor_msgs/msg/Imu` on `imu`

Source: `imu0/data.csv`. Expected column count: **7**.

| Msg field | Source column | Unit / notes |
| --- | --- | --- |
| `header.stamp` | `[0]` timestamp | integer ns → `builtin_interfaces/Time` (§7) |
| `header.frame_id` | constant | `"imu0"` |
| `angular_velocity.x` | `[1]` `w_RS_S_x` | rad s^-1 |
| `angular_velocity.y` | `[2]` `w_RS_S_y` | rad s^-1 |
| `angular_velocity.z` | `[3]` `w_RS_S_z` | rad s^-1 |
| `linear_acceleration.x` | `[4]` `a_RS_S_x` | m s^-2 |
| `linear_acceleration.y` | `[5]` `a_RS_S_y` | m s^-2 |
| `linear_acceleration.z` | `[6]` `a_RS_S_z` | m s^-2 |

Fields with no source in EuRoC (set explicitly, never left to constructor defaults):

| Msg field | Value |
| --- | --- |
| `orientation.x/.y/.z/.w` | `0.0, 0.0, 0.0, 1.0` (neutral; EuRoC IMU has no attitude) |
| `orientation_covariance` | all-zero except `[0] = -1.0` (REP-145 "orientation not available") |
| `angular_velocity_covariance` | all zero (unknown) |
| `linear_acceleration_covariance` | all zero (unknown) |

Units are taken from the CSV header labels as-is: gyro in rad/s, accel in m/s². **No** conversion,
no bias subtraction, no scaling, and no gravity compensation is performed.

### 5.2 `nav_msgs/msg/Odometry` on `odom`

Source: `state_groundtruth_estimate0/data.csv`. Expected column count: **17**.

| Msg field | Source column | Unit / notes |
| --- | --- | --- |
| `header.stamp` | `[0]` timestamp | integer ns → `builtin_interfaces/Time` (§7) |
| `header.frame_id` | constant | `"odom"` |
| `child_frame_id` | constant | `"body"` |
| `pose.pose.position.x/.y/.z` | `[1] [2] [3]` `p_RS_R_x/y/z` | m |
| `pose.pose.orientation.x` | `[5]` `q_RS_x` | — |
| `pose.pose.orientation.y` | `[6]` `q_RS_y` | — |
| `pose.pose.orientation.z` | `[7]` `q_RS_z` | — |
| `pose.pose.orientation.w` | `[4]` `q_RS_w` | **CSV is w-first; msg is x,y,z,w** |
| `twist.twist.linear.x/.y/.z` | `[8] [9] [10]` `v_RS_R_x/y/z` | m s^-1 |
| `twist.twist.angular.x/.y/.z` | *(none)* | `0.0` each |

Deliberately unused columns: `[11..13]` gyro bias, `[14..16]` accel bias. They are parsed (for
validation) but not published.

Covariances (all zero-filled, meaning "unknown"; no REP-145 `-1` sentinel because the pose and
linear velocity *are* populated):

| Msg field | Value |
| --- | --- |
| `pose.covariance[0..35]` | `0.0` |
| `twist.covariance[0..35]` | `0.0` |

Frame semantics: `odom` is the EuRoC world/groundtruth frame (`R`); `body` is the IMU body frame
(`S`). So the message reads "pose of `body` in `odom`". Quaternions are forwarded as recorded —
**no normalization**. If the norm deviates from `1.0` by more than `1e-3`, log one WARN per file
(citing the first offending timestamp). If a row's quaternion has norm `0.0`, substitute
`(0, 0, 0, 1)` for that row and count it in that same warning.

### 5.3 Count invariant

Total messages published = (data rows in `imu0/data.csv`) + (data rows in
`state_groundtruth_estimate0/data.csv`). Each row produces exactly one message; no row is
dropped, merged, or duplicated.

---

## 6. Frames

- `imu0` — IMU body frame label on `imu`. Not published as TF.
- `odom` — world frame label on `odom`.
- `body` — child frame label on `odom`.

No `/tf` or `/tf_static` is published. Frame ids are metadata only; consumers needing a transform
tree must provide `odom → body` themselves (or treat the odometry message as authoritative).

---

## 7. Time

- CSV timestamps are integer **nanoseconds** accumulated since the unix epoch (~`1.4e18` for
  EuRoC). Both files use ns; `state_groundtruth_estimate0`'s header says `#timestamp` without a
  unit — it is still ns.
- Conversion is integer-exact, never floating point (a `float64` cannot represent 19-digit ns):
  - `sec = ts_ns // 1_000_000_000`
  - `nanosec = ts_ns % 1_000_000_000`, and it must land in `[0, 999_999_999]`.
- `ts_ns` must be `>= 0`. Negative timestamps are malformed rows (fatal).
- Header stamps carry the **original recorded time**; `playback_rate` never scales or rewrites
  them. Pacing affects only when a message is published, not what timestamp it carries.
- The node uses the system clock for scheduling (`RCL_SYSTEM_TIME`); it does **not** honor
  `use_sim_time` for stamp generation, and stamps are not derived from `now()`.

---

## 8. CSV parsing rules

Applied identically to both files.

1. Open as UTF-8 text, `splitlines()` semantics; tolerate `\r\n` and a UTF-8 BOM on the first line.
2. **Line classification**, in order:
   - Blank or whitespace-only line ⇒ skip.
   - First non-whitespace character is `#` ⇒ skip (this covers the header line; both EuRoC
     headers begin with `#`). Header text is therefore never interpreted and never validated.
   - Otherwise ⇒ data row.
3. Split a data row on `,`, then `strip()` each field of surrounding whitespace (EuRoC
   groundtruth uses `", "` separators; IMU uses `","`).
4. `[0]` must parse as a base-10 integer literal with optional leading `-`; parse via integer
   parsing, so `1.4e18`, `1403.0`, and empty strings are malformed. Leading `+` is tolerated only
   if the integer parser accepts it.
5. Remaining fields parse as decimal floating point; `nan`/`inf` text is malformed.
6. Column count must equal `7` (IMU) or `17` (GT) exactly. Fewer or more is malformed — including
   a trailing comma, which yields an extra empty field.
7. Timestamps within a file must be **strictly increasing**. A repeated or decreasing timestamp is
   fatal (see §10) — it would break the merged ordering and pacing invariants.
8. Empty input, or a file containing zero data rows (header/comments only), is fatal.

Rationale: replay fidelity is the product. Silently dropping or reordering rows would corrupt any
consumer's state estimate, so malformed data is a hard failure, never a skip-with-warning.

---

## 9. Interleaving and pacing

### 9.1 Merge

Both streams are merged on the original ns timestamp into one publish sequence, ascending.
Ties (identical ns in both files) are broken deterministically: **IMU first, then odometry.**
This makes output reproducible and independent of file read order.

### 9.2 Pacing

- `t0` = timestamp of the first message in the merged sequence.
- For message *i* at source time `ts_i`, the wall-clock deadline is
  `t0 + (ts_i - t0) / playback_rate`, measured on a **monotonic** clock.
- The first message is published immediately (no initial sleep).
- If the deadline is already in the past (slow startup, GC pause, fast rate), publish immediately
  and increment a behind-schedule counter. Never sleep a negative duration, and never skip
  messages to "catch up" — every row is still published exactly once.
- Long gaps are slept in bounded increments (≤ 0.1 s) so `SIGINT` stays responsive.
- `playback_rate > 1.0` compresses gaps; `playback_rate < 1.0` stretches them. Header stamps are
  unchanged either way.
- On end of input: log a summary (message counts per topic, final source timestamp, behind-schedule
  count, number of rows published at catch-up speed) and exit `0`.
- On `SIGINT`/`SIGTERM`: stop promptly, publish nothing further, exit `130`/`143` without error
  output treated as a crash. No partial-message writes are possible.

No looping, no seeking, no start/stop offset in v1.

---

## 10. Failure modes and exit codes

| Condition | Behaviour | Exit |
| --- | --- | --- |
| Normal end of input | summary log | `0` |
| `SIGINT` / `SIGTERM` | clean stop | `130` / `143` |
| `manifest_path` unset, blank, or not a string | fatal, names the parameter | `2` |
| Manifest file missing / unreadable / not valid JSON / top level not an object | fatal, includes path and OS or JSON error | `2` |
| `sequence_name` absent from `sequences` | fatal, includes the requested name and the sorted list of available sequences | `2` |
| `artifacts` missing that key, or `path` missing/`null`/non-string | fatal, names the missing artifact key | `2` |
| Artifact file not a regular file / unreadable | fatal, includes resolved absolute path | `2` |
| Unsupported CSV row (field count, non-integer timestamp, non-finite float, negative timestamp) | fatal, includes file path, 1-based line number, expected vs actual field count or the offending field | `3` |
| Non-increasing timestamps | fatal, includes file, line number, previous and current timestamp | `3` |
| File has zero data rows | fatal | `3` |
| `playback_rate <= 0` / non-finite / wrong type | WARN, clamp to `1.0`, continue | `0` (later) |
| Non-orthonormal quaternion | WARN once per file, forward values | `0` (later) |

All fatal paths raise a single project exception type carrying the message above, log it at
`ERROR`, and exit with the listed code. They must not publish a partial stream: **all input is
validated before any message is published**, so a rejected manifest or malformed CSV produces zero
messages. This is the core atomicity guarantee — consumers either see nothing or see a complete,
ordered replay.

---

## 11. Edge cases and invariants

- **Nullability**: `null` anywhere in the resolution path (`sequences`, the sequence entry,
  `artifacts`, the artifact entry, `path`) is treated as absent ⇒ fatal exit 2, not a crash.
- **Uniqueness**: sequence keys are unique by JSON object semantics; duplicate JSON keys resolve to
  last-wins per the parser, and no additional check is made. Artifact keys are exact, literal
  strings; `imu0/data.csv` and `IMU0/data.csv` are different keys.
- **Ordering**: merged output timestamps are non-decreasing. Within a stream they are strictly
  increasing (enforced). Cross-stream duplicates are permitted and resolved by the IMU-first rule.
- **Concurrency**: the node is single-threaded with one executor; no locks are needed. There is
  exactly one publisher per topic, so `child_frame_id` and frame ids are constant for the whole run
  and safe to cache by subscribers. No TF broadcaster means no competing authority over `odom`
  or `body`.
- **Large files**: streams are processed row-by-row, not fully materialized as message objects.
  Peak memory must stay bounded by the file contents' field widths, not by row count × message
  size.
- **Repeated runs** are independent; nothing is written to disk, no state is persisted.
- **Idempotence**: the same manifest, sequence, and rate always produce the same message sequence
  and stamps; only wall-clock timing varies.
- **Unicode/whitespace**: field whitespace is stripped; no numeric thousands separators or
  locale-specific decimals are accepted (`.` only).

---

## 12. Versioning and compatibility

- Contract version: **1.0.0**. Recorded in this file's header; bump minor for additive topics or
  fields, major for any change to parameter names, defaults, topic names, message types, frame ids,
  or timestamp semantics.
- Manifest schema is consumed version-tolerantly: unknown keys are ignored, extra artifacts are
  ignored, and only the two documented paths are required. A manifest produced by any future
  generator that keeps those two paths keeps working.
- Consumers should depend on: topic names, message types, frame ids, stamp semantics (original ns,
  not scaled), QoS preset, and the guarantee that a run publishes either nothing or the complete
  ordered stream. They should **not** depend on publish latency, queue depth behaviour, log text,
  or the manifest's auxiliary fields.
- Adding `cam0`/`cam1` image replay, loop/seek parameters, or a `use_sim_time`-driven clock is
  additive and would land as a minor bump.

---

## 13. Out of scope for v1

Camera/Leica replay, TF broadcasting, bias publication, covariance synthesis, looping or seeking,
time-scaled stamps, and any output other than the two topics listed in §4.
