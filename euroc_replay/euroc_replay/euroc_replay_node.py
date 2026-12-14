"""EuRoC replay node implementation (docs/contract.md v1, frozen).

Reads a EuRoC Machine Hall sequence described by a manifest JSON file and
republishes two of its artifacts paced to wall-clock time:

* ``imu0/data.csv``                        -> ``sensor_msgs/msg/Imu`` on ``imu``
* ``state_groundtruth_estimate0/data.csv`` -> ``nav_msgs/msg/Odometry`` on ``odom``

Section references in comments point at docs/contract.md.
"""

import heapq
import json
import math
import os
import signal
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
try:
    from rclpy.qos import SensorDataQoS
except ImportError:  # ROS 2 distros without the helper (e.g. Lyrical)
    from rclpy.qos import QoSPresetProfiles
    def SensorDataQoS():
        return QoSPresetProfiles.SENSOR_DATA.value
from sensor_msgs.msg import Imu

from euroc_replay.csv_parsing import (
    EurocReplayError,
    GT_FIELD_COUNT,
    IMU_FIELD_COUNT,
    ns_to_ros_time,
    parse_csv_file,
)

NODE_NAME = 'euroc_replay'
IMU_TOPIC = 'imu'  # §4: relative topic names, remappable under the namespace
ODOM_TOPIC = 'odom'
IMU_FRAME_ID = 'imu0'  # §6
ODOM_FRAME_ID = 'odom'
BODY_FRAME_ID = 'body'
IMU_ARTIFACT_KEY = 'imu0/data.csv'  # §3: literal artifact keys
GT_ARTIFACT_KEY = 'state_groundtruth_estimate0/data.csv'
DEFAULT_SEQUENCE_NAME = 'MH_01_easy'  # §2
DEFAULT_PLAYBACK_RATE = 1.0
QUATERNION_NORM_TOLERANCE = 1e-3  # §5.2
_MAX_SLEEP_CHUNK_S = 0.1  # §9.2: bounded sleep increments keep SIGINT responsive
_SPIN_TAIL_S = 2e-4  # busy-waited tail; sleep overshoot would be misread as lateness
_BEHIND_EPSILON_S = 1e-6  # lateness threshold for the behind-schedule counter (§9.2)

# §10 exit codes.
EXIT_OK = 0
EXIT_INTERNAL_ERROR = 1
EXIT_FATAL_STARTUP = 2
EXIT_FATAL_DATA = 3
EXIT_SIGINT = 130
EXIT_SIGTERM = 143

_NS_PER_SECOND = 1_000_000_000

_stop_signum = None  # set by _handle_signal; single-threaded per §11


def _handle_signal(signum, _frame):
    """SIGINT/SIGTERM handler: record the signal and let the loop stop at its next check."""
    global _stop_signum
    _stop_signum = signum


def _stop_requested():
    """Return True once SIGINT/SIGTERM has been received."""
    return _stop_signum is not None


def _read_playback_rate(node):
    """Read ``playback_rate``; invalid values WARN and clamp to 1.0 (§2, §10)."""
    try:
        node.declare_parameter('playback_rate', DEFAULT_PLAYBACK_RATE)
        raw = node.get_parameter('playback_rate').value
    except Exception as exc:  # e.g. an incompatible override type
        node.get_logger().warn(
            f"parameter 'playback_rate' could not be read ({exc}); "
            f'substituting {DEFAULT_PLAYBACK_RATE}')
        return DEFAULT_PLAYBACK_RATE
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        node.get_logger().warn(
            f"parameter 'playback_rate' must be a number; received {raw!r}; "
            f'substituting {DEFAULT_PLAYBACK_RATE}')
        return DEFAULT_PLAYBACK_RATE
    rate = float(raw)
    if not math.isfinite(rate) or rate <= 0.0:
        node.get_logger().warn(
            f"parameter 'playback_rate' must be > 0 and finite; received "
            f'{rate!r}; substituting {DEFAULT_PLAYBACK_RATE}')
        return DEFAULT_PLAYBACK_RATE
    return rate


def _read_parameters(node):
    """Read and validate the three declared parameters (§2).

    Returns ``(manifest_path, sequence_name, playback_rate)``. Raises
    :class:`EurocReplayError` with exit code 2 when ``manifest_path`` or
    ``sequence_name`` is unset, blank, or not a string.
    """
    try:
        # No usable default: unset yields the empty string, which is fatal.
        node.declare_parameter('manifest_path', '')
        manifest_path = node.get_parameter('manifest_path').value
    except Exception as exc:
        raise EurocReplayError(
            f"parameter 'manifest_path' could not be declared or read: {exc}",
            EXIT_FATAL_STARTUP) from None
    if not isinstance(manifest_path, str) or not manifest_path.strip():
        raise EurocReplayError(
            "parameter 'manifest_path' is unset or blank; a non-blank path to "
            'the manifest JSON file is required', EXIT_FATAL_STARTUP)

    try:
        node.declare_parameter('sequence_name', DEFAULT_SEQUENCE_NAME)
        sequence_name = node.get_parameter('sequence_name').value
    except Exception as exc:
        raise EurocReplayError(
            f"parameter 'sequence_name' could not be declared or read: {exc}",
            EXIT_FATAL_STARTUP) from None
    if not isinstance(sequence_name, str) or not sequence_name:
        raise EurocReplayError(
            "parameter 'sequence_name' must be a non-empty string",
            EXIT_FATAL_STARTUP)

    # §2: manifest_path is trimmed; sequence_name is an exact, case-sensitive key.
    return manifest_path.strip(), sequence_name, _read_playback_rate(node)


def _resolve_artifact_paths(manifest_path, sequence_name):
    """Resolve the two artifact CSV paths from the manifest (§3).

    Returns ``(imu_path, gt_path)``. Any failure — unreadable manifest,
    invalid JSON, unknown sequence, missing artifact key, missing file —
    raises :class:`EurocReplayError` with exit code 2. All other manifest
    content is informational and ignored (§3.6).
    """
    abs_manifest_path = os.path.abspath(manifest_path)
    try:
        with open(abs_manifest_path, 'r', encoding='utf-8') as handle:
            document = json.load(handle)
    except OSError as exc:
        raise EurocReplayError(
            f'failed to read manifest {manifest_path!r}: {exc}',
            EXIT_FATAL_STARTUP) from None
    except json.JSONDecodeError as exc:
        raise EurocReplayError(
            f'manifest {manifest_path!r} is not valid JSON: {exc}',
            EXIT_FATAL_STARTUP) from None
    if not isinstance(document, dict):
        raise EurocReplayError(
            f'manifest {manifest_path!r} top level is not a JSON object',
            EXIT_FATAL_STARTUP)

    sequences = document.get('sequences')
    if not isinstance(sequences, dict):
        sequences = {}
    if sequence_name not in sequences:
        available = ', '.join(sorted(sequences)) or '(none)'
        raise EurocReplayError(
            f'sequence {sequence_name!r} not found in manifest '
            f'{manifest_path!r}; available sequences: {available}',
            EXIT_FATAL_STARTUP)
    entry = sequences[sequence_name]
    if not isinstance(entry, dict):
        raise EurocReplayError(
            f'manifest entry for sequence {sequence_name!r} is not a JSON '
            'object', EXIT_FATAL_STARTUP)
    artifacts = entry.get('artifacts')
    if not isinstance(artifacts, dict):
        artifacts = {}

    manifest_dir = os.path.dirname(abs_manifest_path)
    resolved_paths = {}
    for key in (IMU_ARTIFACT_KEY, GT_ARTIFACT_KEY):
        artifact = artifacts.get(key)
        raw_path = artifact.get('path') if isinstance(artifact, dict) else None
        if not isinstance(raw_path, str):
            raise EurocReplayError(
                f"manifest {manifest_path!r}: artifact {key!r} is missing a "
                "'path' string", EXIT_FATAL_STARTUP)
        if os.path.isabs(raw_path):
            resolved = raw_path  # §3.5: absolute paths are used verbatim
        else:
            resolved = os.path.normpath(os.path.join(manifest_dir, raw_path))
        if not os.path.isfile(resolved):
            raise EurocReplayError(
                f'artifact {key!r} file {resolved!r} does not exist or is not '
                'a regular file', EXIT_FATAL_STARTUP)
        resolved_paths[key] = resolved
    return resolved_paths[IMU_ARTIFACT_KEY], resolved_paths[GT_ARTIFACT_KEY]


def _merge_streams(imu_rows, gt_rows):
    """Merge both streams on the original ns timestamp, ascending (§9.1).

    Ties (identical ns in both files) are broken deterministically: IMU
    first, then odometry — via the (timestamp, kind) sort key.
    """
    imu_stream = ((ts_ns, 0, values) for ts_ns, values in imu_rows)  # 0: IMU
    gt_stream = ((ts_ns, 1, values) for ts_ns, values in gt_rows)  # 1: odometry
    return heapq.merge(imu_stream, gt_stream, key=lambda row: (row[0], row[1]))


def _set_stamp(header, ts_ns):
    """Integer-exact ns -> ``builtin_interfaces/Time`` conversion (§7).

    Delegates to :func:`euroc_replay.csv_parsing.ns_to_ros_time`.
    ``ts_ns >= 0`` is enforced at parse time, so ``nanosec`` lands in
    ``[0, 999_999_999]``. Stamps carry the original recorded time and are
    never scaled by ``playback_rate``.
    """
    header.stamp.sec, header.stamp.nanosec = ns_to_ros_time(ts_ns)


def _build_imu_message(ts_ns, values):
    """Map one ``imu0/data.csv`` row to ``sensor_msgs/msg/Imu`` (§5.1).

    ``values`` is (gyro x, y, z, accel x, y, z) in rad/s and m/s². No unit
    conversion, bias subtraction, scaling, or gravity compensation.
    """
    msg = Imu()
    _set_stamp(msg.header, ts_ns)
    msg.header.frame_id = IMU_FRAME_ID
    msg.orientation.x = 0.0
    msg.orientation.y = 0.0
    msg.orientation.z = 0.0
    msg.orientation.w = 1.0  # neutral: EuRoC IMU rows carry no attitude
    orientation_covariance = [0.0] * 9
    orientation_covariance[0] = -1.0  # REP-145: orientation not available
    msg.orientation_covariance = orientation_covariance
    msg.angular_velocity.x = values[0]
    msg.angular_velocity.y = values[1]
    msg.angular_velocity.z = values[2]
    msg.linear_acceleration.x = values[3]
    msg.linear_acceleration.y = values[4]
    msg.linear_acceleration.z = values[5]
    msg.angular_velocity_covariance = [0.0] * 9  # unknown (§5.1)
    msg.linear_acceleration_covariance = [0.0] * 9  # unknown (§5.1)
    return msg


def _build_odometry_message(ts_ns, values):
    """Map one groundtruth row to ``nav_msgs/msg/Odometry`` (§5.2).

    ``values`` is (p_x, p_y, p_z, q_w, q_x, q_y, q_z, v_x, v_y, v_z, then
    the six unused bias columns). The CSV is w-first; the message is x, y,
    z, w. Quaternions are forwarded as recorded with no normalization.

    Returns ``(msg, quaternion_ok)``; ``quaternion_ok`` is False when the
    row's quaternion norm is zero (substituted with the neutral quaternion
    (0, 0, 0, 1) for that row) or deviates from 1.0 by more than
    ``QUATERNION_NORM_TOLERANCE``. The caller aggregates one WARN per file.
    """
    msg = Odometry()
    _set_stamp(msg.header, ts_ns)
    msg.header.frame_id = ODOM_FRAME_ID
    msg.child_frame_id = BODY_FRAME_ID
    msg.pose.pose.position.x = values[0]
    msg.pose.pose.position.y = values[1]
    msg.pose.pose.position.z = values[2]
    q_w, q_x, q_y, q_z = values[3], values[4], values[5], values[6]
    quaternion_ok = True
    norm = math.sqrt(q_x * q_x + q_y * q_y + q_z * q_z + q_w * q_w)
    if norm == 0.0:
        q_x = q_y = q_z = 0.0
        q_w = 1.0
        quaternion_ok = False
    elif abs(norm - 1.0) > QUATERNION_NORM_TOLERANCE:
        quaternion_ok = False  # forwarded as recorded (§5.2)
    msg.pose.pose.orientation.x = q_x
    msg.pose.pose.orientation.y = q_y
    msg.pose.pose.orientation.z = q_z
    msg.pose.pose.orientation.w = q_w
    msg.twist.twist.linear.x = values[7]
    msg.twist.twist.linear.y = values[8]
    msg.twist.twist.linear.z = values[9]
    msg.twist.twist.angular.x = 0.0  # no source in the CSV (§5.2)
    msg.twist.twist.angular.y = 0.0
    msg.twist.twist.angular.z = 0.0
    msg.pose.covariance = [0.0] * 36  # unknown (§5.2)
    msg.twist.covariance = [0.0] * 36
    return msg, quaternion_ok


def _wait_until(deadline):
    """Sleep until the monotonic ``deadline`` in bounded increments (§9.2).

    Increments are capped at ``_MAX_SLEEP_CHUNK_S`` so SIGINT/SIGTERM stay
    responsive. The sub-millisecond tail is busy-waited because
    :func:`time.sleep` overshoots by tens of microseconds, which the 1e-6 s
    behind-schedule epsilon would otherwise misreport as lateness. Never
    sleeps a negative duration. Returns True when a stop signal arrived
    before the deadline.
    """
    while not _stop_requested():
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return False
        if remaining > _SPIN_TAIL_S:
            time.sleep(min(remaining - _SPIN_TAIL_S, _MAX_SLEEP_CHUNK_S))
        else:
            while not _stop_requested() and time.monotonic() < deadline:
                pass
            return _stop_requested()
    return True


def _replay(merged, imu_pub, odom_pub, playback_rate):
    """Paced publish loop over the merged stream (§9).

    Returns a stats dict; ``stop_signum`` is non-None when SIGINT/SIGTERM
    interrupted the run, in which case nothing further is published.
    """
    stats = {
        'imu_count': 0,
        'odom_count': 0,
        'behind_count': 0,
        'quat_bad_count': 0,
        'quat_first_bad_ts': None,
        'final_ts': None,
        'stop_signum': None,
    }
    started = False  # False until the first message has been published
    t0_ns = None
    pace_start = None
    for ts_ns, kind, values in merged:
        if _stop_requested():
            stats['stop_signum'] = _stop_signum
            return stats
        if t0_ns is None:
            # §9.2: t0 is the first merged timestamp; the first message is
            # published immediately (no initial sleep).
            t0_ns = ts_ns
            pace_start = time.monotonic()
        deadline = pace_start + (ts_ns - t0_ns) / (playback_rate * _NS_PER_SECOND)
        if started and _wait_until(deadline):
            stats['stop_signum'] = _stop_signum
            return stats
        # Behind-schedule counter (§9.2). The first message is exempt: its
        # deadline is the loop start itself, so startup latency must not
        # count as lateness. For later messages, lateness beyond the 1e-6 s
        # epsilon means the deadline was already in the past: publish
        # immediately and count it — never skip messages to catch up.
        if started and time.monotonic() > deadline + _BEHIND_EPSILON_S:
            stats['behind_count'] += 1
        if kind == 0:
            imu_pub.publish(_build_imu_message(ts_ns, values))
            stats['imu_count'] += 1
        else:
            msg, quaternion_ok = _build_odometry_message(ts_ns, values)
            if not quaternion_ok:
                stats['quat_bad_count'] += 1
                if stats['quat_first_bad_ts'] is None:
                    stats['quat_first_bad_ts'] = ts_ns
            odom_pub.publish(msg)
            stats['odom_count'] += 1
        stats['final_ts'] = ts_ns
        started = True
    return stats


def main(argv=None):
    """Console-script entry point: runs the replay and returns the exit code (§10)."""
    global _stop_signum
    _stop_signum = None
    node = None  # initialized up front so the finally block can never hit an unbound name
    previous_handlers = []
    try:
        rclpy.init()
        try:
            previous_handlers.append(
                (signal.SIGINT, signal.signal(signal.SIGINT, _handle_signal)))
            previous_handlers.append(
                (signal.SIGTERM, signal.signal(signal.SIGTERM, _handle_signal)))
        except ValueError:
            # Not the main thread (embedded use): fall back to KeyboardInterrupt.
            previous_handlers = []
        node = Node(NODE_NAME)

        # §10 atomicity: ALL input is validated before any publisher exists
        # or any message is published. A rejected manifest or malformed CSV
        # produces zero messages: consumers see nothing or the complete,
        # ordered replay.
        manifest_path, sequence_name, playback_rate = _read_parameters(node)
        imu_path, gt_path = _resolve_artifact_paths(manifest_path, sequence_name)
        imu_rows = parse_csv_file(imu_path, IMU_FIELD_COUNT)
        gt_rows = parse_csv_file(gt_path, GT_FIELD_COUNT)
        merged = _merge_streams(imu_rows, gt_rows)

        # Publishers are created only after every input is validated (§4).
        imu_pub = node.create_publisher(Imu, IMU_TOPIC, SensorDataQoS())
        odom_pub = node.create_publisher(Odometry, ODOM_TOPIC, SensorDataQoS())

        stats = _replay(merged, imu_pub, odom_pub, playback_rate)

        if stats['stop_signum'] is not None:
            node.get_logger().info(
                f"stopped by signal {stats['stop_signum']} after "
                f"{stats['imu_count']} Imu and {stats['odom_count']} Odometry "
                'messages')
            return EXIT_SIGINT if stats['stop_signum'] == signal.SIGINT else EXIT_SIGTERM

        # §5.2: exactly one WARN per file, citing the count and the first
        # offending timestamp; zero-norm rows were substituted per row.
        if stats['quat_bad_count'] > 0:
            node.get_logger().warn(
                f"'{GT_ARTIFACT_KEY}': {stats['quat_bad_count']} quaternion(s) "
                f'with zero norm or a norm deviating from 1.0 by more than '
                f'{QUATERNION_NORM_TOLERANCE}; first offending timestamp '
                f"{stats['quat_first_bad_ts']} ns; zero-norm rows were "
                'substituted with (0, 0, 0, 1), all other values were '
                'forwarded as recorded')

        # §9.2 end-of-input summary; rows published at catch-up speed are
        # exactly the behind-schedule rows.
        node.get_logger().info(
            f"replay complete: {stats['imu_count']} Imu messages on "
            f"'{IMU_TOPIC}' and {stats['odom_count']} Odometry messages on "
            f"'{ODOM_TOPIC}'; final source timestamp {stats['final_ts']} ns; "
            f"behind-schedule messages: {stats['behind_count']}; messages "
            f"published at catch-up speed: {stats['behind_count']}")
        return EXIT_OK
    except EurocReplayError as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f'[ERROR] [{NODE_NAME}]: {exc}', file=sys.stderr)
        return exc.exit_code
    except KeyboardInterrupt:
        return EXIT_SIGINT
    except Exception as exc:  # unexpected internal failure, never a silent crash
        if node is not None:
            node.get_logger().error(f'internal error: {exc!r}')
        else:
            print(f'[ERROR] [{NODE_NAME}]: internal error: {exc!r}', file=sys.stderr)
        return EXIT_INTERNAL_ERROR
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for signum, previous in reversed(previous_handlers):
            try:
                signal.signal(signum, previous)
            except ValueError:
                pass


if __name__ == '__main__':
    sys.exit(main())
