"""CSV parsing utilities for the EuRoC dataset (docs/contract.md §8).

Implements the shared row-level parsing rules for ``imu0/data.csv``
(7 fields) and ``state_groundtruth_estimate0/data.csv`` (17 fields):
line classification, exact field counts, strict integer-nanosecond
timestamps, finite decimal floats, strictly increasing timestamps within a
file, and the zero-data-rows fatality. Malformed data is always a hard
failure, never a skip-with-warning (§8 rationale).
"""

import argparse
import math
import sys

IMU_FIELD_COUNT = 7
GT_FIELD_COUNT = 17
_KNOWN_FIELD_COUNTS = (IMU_FIELD_COUNT, GT_FIELD_COUNT)
_NS_PER_SECOND = 1_000_000_000


class EurocReplayError(Exception):
    """Single project fatal error type (docs/contract.md §10).

    ``exit_code`` is the process exit code the caller must use: ``2`` for
    startup failures (parameters, manifest, unreadable inputs) and ``3`` for
    malformed or empty CSV data.
    """

    def __init__(self, message, exit_code):
        super().__init__(message)
        self.exit_code = exit_code


def parse_ns_timestamp(text):
    """Parse one timestamp string as a non-negative base-10 int in ns (§7, §8.4).

    Surrounding whitespace is stripped. ``1.4e18``, ``1403.0`` and empty
    strings do not parse as integers and are malformed. Negative values are
    malformed (§7). Leading ``+`` is tolerated because the integer parser
    accepts it (§8.4). Raises :class:`EurocReplayError` with exit code 3.
    """
    try:
        ts_ns = int(text.strip(), 10)
    except (ValueError, AttributeError):
        raise EurocReplayError(
            f'timestamp field {text!r} is not a base-10 integer '
            'nanosecond value', 3) from None
    if ts_ns < 0:
        raise EurocReplayError(
            f'timestamp {ts_ns} is negative', 3)
    return ts_ns


def ns_to_ros_time(ts_ns):
    """Split an integer nanosecond timestamp into ROS ``(sec, nanosec)`` (§7).

    Returns a tuple of ints via integer floor division and modulo, so the
    conversion is exact and ``nanosec`` lands in ``[0, 999_999_999]``.
    Raises :class:`EurocReplayError` with exit code 3 if ``ts_ns < 0``.
    """
    if ts_ns < 0:
        raise EurocReplayError(f'timestamp {ts_ns} is negative', 3)
    return ts_ns // _NS_PER_SECOND, ts_ns % _NS_PER_SECOND


def parse_timestamp_field(text, path, line_no):
    """Parse column 0 as a base-10 integer nanosecond timestamp (§7, §8.4).

    Thin context-adding wrapper around :func:`parse_ns_timestamp` for use
    inside :func:`parse_csv_file`; the error message is prefixed with the
    file path and line number.
    """
    try:
        return parse_ns_timestamp(text)
    except EurocReplayError as exc:
        raise EurocReplayError(
            f'{path}: line {line_no}: {exc}', 3) from None


def parse_float_field(text, path, line_no, column):
    """Parse one data column as a finite decimal float (§8.5).

    ``nan``/``inf`` text parses with :func:`float` but is rejected because
    the value is not finite.
    """
    try:
        value = float(text)
    except ValueError:
        raise EurocReplayError(
            f'{path}: line {line_no}: field [{column}] {text!r} is not a '
            'decimal number', 3) from None
    if not math.isfinite(value):
        raise EurocReplayError(
            f'{path}: line {line_no}: field [{column}] {text!r} is not '
            'finite', 3)
    return value


def parse_csv_file(path, expected_field_count):
    """Parse one EuRoC CSV file into ``(ts_ns, values)`` row tuples (§8).

    ``values`` holds the remaining fields as floats in column order (the
    timestamp is excluded). Raises :class:`EurocReplayError` with exit code
    3 for malformed or empty data, and exit code 2 when the file cannot be
    read at all (§10: unreadable artifact).

    Rows are parsed one at a time and stored as plain tuples, not as ROS
    messages (§11: memory bounded by the file contents, not by row count ×
    message size).
    """
    rows = []
    previous_ts = None
    try:
        with open(path, 'r', encoding='utf-8-sig') as handle:
            # Text-mode iteration tolerates \r\n; utf-8-sig strips a BOM (§8.1).
            for line_no, raw_line in enumerate(handle, start=1):
                line = raw_line.strip()
                if not line or line[0] == '#':
                    # Blank line or header/comment: skipped (§8.2).
                    continue
                fields = [field.strip() for field in line.split(',')]
                if len(fields) != expected_field_count:
                    raise EurocReplayError(
                        f'{path}: line {line_no}: expected {expected_field_count} '
                        f'fields, got {len(fields)}', 3)
                ts_ns = parse_timestamp_field(fields[0], path, line_no)
                values = tuple(
                    parse_float_field(field, path, line_no, column)
                    for column, field in enumerate(fields[1:], start=1))
                if previous_ts is not None and ts_ns <= previous_ts:
                    raise EurocReplayError(
                        f'{path}: line {line_no}: timestamp {ts_ns} is not '
                        f'strictly greater than the previous timestamp '
                        f'{previous_ts}', 3)
                rows.append((ts_ns, values))
                previous_ts = ts_ns
    except UnicodeDecodeError as exc:
        raise EurocReplayError(
            f'cannot read CSV file {path} as UTF-8 text: {exc}', 2) from None
    except OSError as exc:
        raise EurocReplayError(
            f'cannot read CSV file {path}: {exc}', 2) from None
    if not rows:
        raise EurocReplayError(
            f'{path}: contains no data rows', 3)
    return rows


def _sniff_field_count(path):
    """Infer the expected field count from the first data row (CLI helper)."""
    try:
        with open(path, 'r', encoding='utf-8-sig') as handle:
            for raw_line in handle:
                line = raw_line.strip()
                if not line or line[0] == '#':
                    continue
                count = len(line.split(','))
                if count in _KNOWN_FIELD_COUNTS:
                    return count
                raise EurocReplayError(
                    f'{path}: first data row has {count} fields; expected one '
                    f'of {list(_KNOWN_FIELD_COUNTS)}', 3)
    except EurocReplayError:
        raise
    except UnicodeDecodeError as exc:
        raise EurocReplayError(
            f'cannot read CSV file {path} as UTF-8 text: {exc}', 2) from None
    except OSError as exc:
        raise EurocReplayError(
            f'cannot read CSV file {path}: {exc}', 2) from None
    raise EurocReplayError(f'{path}: contains no data rows', 3)


def main(argv=None):
    """Command-line entry: parse a EuRoC CSV and report row count and range.

    Usage: ``python -m euroc_replay.csv_parsing FILE [--field-count {7,17}]``.
    Returns the process exit code (0 on success, 2/3 per §10).
    """
    parser = argparse.ArgumentParser(
        prog='euroc_replay.csv_parsing',
        description='Parse a EuRoC data.csv and report its row count and '
                    'timestamp range.')
    parser.add_argument('csv_file', help='path to a EuRoC data.csv file')
    parser.add_argument(
        '--field-count', type=int, choices=_KNOWN_FIELD_COUNTS, default=None,
        help='expected field count (default: infer from the first data row)')
    args = parser.parse_args(argv)
    try:
        if args.field_count is None:
            expected = _sniff_field_count(args.csv_file)
        else:
            expected = args.field_count
        rows = parse_csv_file(args.csv_file, expected)
    except EurocReplayError as exc:
        print(f'euroc_replay.csv_parsing: error: {exc}', file=sys.stderr)
        return exc.exit_code
    print(f'{args.csv_file}: {len(rows)} data rows, {expected} fields, '
          f'timestamps {rows[0][0]}..{rows[-1][0]} ns')
    return 0


if __name__ == '__main__':
    sys.exit(main())
