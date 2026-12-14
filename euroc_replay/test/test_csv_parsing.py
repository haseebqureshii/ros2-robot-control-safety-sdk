"""Tests for euroc_replay.csv_parsing (docs/contract.md §7, §8, §10).

Covers the pure helpers (:func:`parse_ns_timestamp`, :func:`ns_to_ros_time`)
and the row-level CSV parsing rules for 7-field IMU files and 17-field
groundtruth state files, including the §10 exit codes carried on
:class:`EurocReplayError`.
"""

import pytest

from euroc_replay.csv_parsing import (
    EurocReplayError,
    GT_FIELD_COUNT,
    IMU_FIELD_COUNT,
    main as csv_parsing_main,
    ns_to_ros_time,
    parse_csv_file,
    parse_ns_timestamp,
    parse_timestamp_field,
)

TS0 = 1403636579356355  # EuRoC-style ns timestamp
TS1 = TS0 + 100_000_000  # +0.1 s

IMU_ROW0 = f'{TS0},0.1,-0.2,0.3,9.81,-0.1,0.05'
IMU_ROW1 = f'{TS1},-0.1,0.2,-0.3,-9.81,0.1,-0.05'
# w-first quaternion in columns 3..6 (qw, qx, qy, qz), then velocity and the
# six unused bias columns: 1 + 3 + 4 + 3 + 6 = 17 fields.
GT_ROW0 = (f'{TS0},1.5,-2.5,3.5,0.7071067811865476,0.0,0.7071067811865475,0.0,'
           '0.1,0.2,0.3,0.001,0.002,0.003,0.01,0.02,0.03')


def write_csv(path, lines, bom=False, crlf=False):
    """Write CSV lines to ``path``; explicit BOM and CRLF control."""
    eol = '\r\n' if crlf else '\n'
    content = eol.join(lines) + eol
    encoding = 'utf-8-sig' if bom else 'utf-8'
    path.write_bytes(content.encode(encoding))
    return str(path)


def expect_error(func, *args, exit_code):
    """Assert ``func`` raises EurocReplayError with the given exit code."""
    with pytest.raises(EurocReplayError) as excinfo:
        func(*args)
    assert excinfo.value.exit_code == exit_code
    return excinfo.value


# ---------------------------------------------------------------------------
# parse_ns_timestamp
# ---------------------------------------------------------------------------

def test_parse_ns_timestamp_valid():
    assert parse_ns_timestamp(str(TS0)) == TS0
    assert parse_ns_timestamp('0') == 0
    assert parse_ns_timestamp('+42') == 42  # leading + tolerated (§8.4)


def test_parse_ns_timestamp_strips_whitespace():
    assert parse_ns_timestamp(f'  {TS0}  ') == TS0
    assert parse_ns_timestamp(f'\t{TS0}\n') == TS0


def test_parse_ns_timestamp_negative_is_malformed():
    expect_error(parse_ns_timestamp, '-1', exit_code=3)
    expect_error(parse_ns_timestamp, f' {-TS0} ', exit_code=3)


@pytest.mark.parametrize('text', ['1.4e18', '1403.0', 'nan', 'inf', 'abc',
                                  '0x10', '', '   '])
def test_parse_ns_timestamp_non_integer_is_malformed(text):
    error = expect_error(parse_ns_timestamp, text, exit_code=3)
    assert 'not a base-10 integer' in str(error)


def test_parse_timestamp_field_adds_file_context():
    # Backward-compat wrapper: same verdict, message carries path and line.
    error = expect_error(parse_timestamp_field, '1403.0', 'a.csv', 7,
                         exit_code=3)
    assert 'a.csv: line 7' in str(error)
    assert parse_timestamp_field(str(TS0), 'a.csv', 1) == TS0


# ---------------------------------------------------------------------------
# ns_to_ros_time
# ---------------------------------------------------------------------------

def test_ns_to_ros_time_basic():
    assert ns_to_ros_time(TS0) == (TS0 // 1_000_000_000, TS0 % 1_000_000_000)
    assert ns_to_ros_time(TS0) == (1403636, 579356355)
    sec, nanosec = ns_to_ros_time(1_500_000_000_123)
    assert (sec, nanosec) == (1500, 123)


def test_ns_to_ros_time_exact_second():
    assert ns_to_ros_time(5_000_000_000) == (5, 0)


def test_ns_to_ros_time_large_ns():
    # ~1.4e18 ns, on and off a whole second boundary.
    assert ns_to_ros_time(1_400_000_000_000_000_000) == (1_400_000_000, 0)
    assert ns_to_ros_time(1_400_000_000_123_456_789) == (1_400_000_000,
                                                         123_456_789)


def test_ns_to_ros_time_zero():
    assert ns_to_ros_time(0) == (0, 0)


def test_ns_to_ros_time_returns_ints_in_range():
    sec, nanosec = ns_to_ros_time(TS0)
    assert isinstance(sec, int) and isinstance(nanosec, int)
    assert 0 <= nanosec <= 999_999_999


def test_ns_to_ros_time_negative_is_malformed():
    expect_error(ns_to_ros_time, -1, exit_code=3)
    expect_error(ns_to_ros_time, -1_400_000_000_000_000_000, exit_code=3)


# ---------------------------------------------------------------------------
# parse_csv_file: IMU (7 fields)
# ---------------------------------------------------------------------------

def test_parse_csv_file_imu_header_no_spaces(tmp_path):
    path = write_csv(tmp_path / 'data.csv',
                     ['#timestamp,w_x,w_y,w_z,a_x,a_y,a_z',
                      IMU_ROW0, IMU_ROW1])
    rows = parse_csv_file(path, IMU_FIELD_COUNT)
    assert len(rows) == 2
    assert rows[0][0] == TS0
    assert rows[0][1] == (0.1, -0.2, 0.3, 9.81, -0.1, 0.05)
    assert rows[1][0] == TS1
    assert all(isinstance(v, float) for _, values in rows for v in values)


def test_parse_csv_file_imu_header_with_spaces(tmp_path):
    path = write_csv(tmp_path / 'data.csv',
                     ['#timestamp, w_x [rad/s], w_y [rad/s], w_z [rad/s], '
                      'a_x [m/s^2], a_y [m/s^2], a_z [m/s^2]',
                      IMU_ROW0, IMU_ROW1])
    rows = parse_csv_file(path, IMU_FIELD_COUNT)
    assert len(rows) == 2
    assert rows[0][0] == TS0


def test_parse_csv_file_imu_blank_and_comment_lines(tmp_path):
    path = write_csv(tmp_path / 'data.csv',
                     ['# leading comment',
                      '',
                      IMU_ROW0,
                      '   ',
                      '# mid-file comment',
                      IMU_ROW1,
                      ''])
    rows = parse_csv_file(path, IMU_FIELD_COUNT)
    assert [ts for ts, _ in rows] == [TS0, TS1]


def test_parse_csv_file_imu_bom(tmp_path):
    path = write_csv(tmp_path / 'data.csv',
                     ['#timestamp,w_x,w_y,w_z,a_x,a_y,a_z', IMU_ROW0],
                     bom=True)
    rows = parse_csv_file(path, IMU_FIELD_COUNT)
    assert rows == [(TS0, (0.1, -0.2, 0.3, 9.81, -0.1, 0.05))]


def test_parse_csv_file_imu_crlf(tmp_path):
    path = write_csv(tmp_path / 'data.csv', [IMU_ROW0, IMU_ROW1], crlf=True)
    rows = parse_csv_file(path, IMU_FIELD_COUNT)
    assert [ts for ts, _ in rows] == [TS0, TS1]
    assert rows[1][1] == (-0.1, 0.2, -0.3, -9.81, 0.1, -0.05)


def test_parse_csv_file_imu_strips_fields(tmp_path):
    row = f'  {TS0} ,  0.1 , -0.2 ,0.3,\t9.81\t, -0.1 , 0.05  '
    path = write_csv(tmp_path / 'data.csv', [row])
    rows = parse_csv_file(path, IMU_FIELD_COUNT)
    assert rows == [(TS0, (0.1, -0.2, 0.3, 9.81, -0.1, 0.05))]


def test_parse_csv_file_imu_monotonic_enforced(tmp_path):
    # Equal timestamps are not strictly increasing.
    path = write_csv(tmp_path / 'equal.csv', [IMU_ROW0, IMU_ROW0])
    error = expect_error(parse_csv_file, path, IMU_FIELD_COUNT, exit_code=3)
    assert 'strictly greater' in str(error)
    # Decreasing timestamps likewise.
    path = write_csv(tmp_path / 'decreasing.csv', [IMU_ROW1, IMU_ROW0])
    error = expect_error(parse_csv_file, path, IMU_FIELD_COUNT, exit_code=3)
    assert 'strictly greater' in str(error)


@pytest.mark.parametrize('row', [
    f'{TS0},0.1,0.2,0.3,9.81,0.0',  # 6 fields
    f'{TS0},0.1,0.2,0.3,9.81,0.0,0.05,1.0',  # 8 fields
])
def test_parse_csv_file_imu_wrong_field_count(tmp_path, row):
    path = write_csv(tmp_path / 'data.csv', [row])
    error = expect_error(parse_csv_file, path, IMU_FIELD_COUNT, exit_code=3)
    assert 'fields' in str(error)


@pytest.mark.parametrize('bad_value', ['nan', 'inf', '-inf', 'NaN', 'abc', ''])
def test_parse_csv_file_imu_non_finite_or_non_float_value(tmp_path, bad_value):
    row = f'{TS0},0.1,0.2,0.3,{bad_value},0.0,0.05'
    path = write_csv(tmp_path / 'data.csv', [row])
    error = expect_error(parse_csv_file, path, IMU_FIELD_COUNT, exit_code=3)
    assert 'field [4]' in str(error)


def test_parse_csv_file_imu_negative_timestamp(tmp_path):
    row = f'-{TS0},0.1,0.2,0.3,9.81,0.0,0.05'
    path = write_csv(tmp_path / 'data.csv', [row])
    error = expect_error(parse_csv_file, path, IMU_FIELD_COUNT, exit_code=3)
    assert 'negative' in str(error)


def test_parse_csv_file_imu_non_integer_timestamp(tmp_path):
    row = f'{TS0}.0,0.1,0.2,0.3,9.81,0.0,0.05'
    path = write_csv(tmp_path / 'data.csv', [row])
    error = expect_error(parse_csv_file, path, IMU_FIELD_COUNT, exit_code=3)
    assert 'not a base-10 integer' in str(error)


def test_parse_csv_file_imu_zero_rows(tmp_path):
    path = write_csv(tmp_path / 'data.csv',
                     ['#timestamp,w_x,w_y,w_z,a_x,a_y,a_z', ''])
    error = expect_error(parse_csv_file, path, IMU_FIELD_COUNT, exit_code=3)
    assert 'no data rows' in str(error)


def test_parse_csv_file_missing_file_exit_2(tmp_path):
    error = expect_error(parse_csv_file, str(tmp_path / 'missing.csv'),
                         IMU_FIELD_COUNT, exit_code=2)
    assert 'cannot read CSV file' in str(error)


# ---------------------------------------------------------------------------
# parse_csv_file: groundtruth state (17 fields)
# ---------------------------------------------------------------------------

def test_parse_csv_file_state_17_cols_w_first_quaternion(tmp_path):
    path = write_csv(tmp_path / 'data.csv', [GT_ROW0])
    rows = parse_csv_file(path, GT_FIELD_COUNT)
    assert len(rows) == 1
    ts, values = rows[0]
    assert ts == TS0
    assert len(values) == GT_FIELD_COUNT - 1
    assert values[0:3] == (1.5, -2.5, 3.5)  # position
    # CSV is w-first (§5.2): qw, qx, qy, qz forwarded as recorded.
    assert values[3] == pytest.approx(0.7071067811865476)  # qw
    assert values[4] == 0.0  # qx
    assert values[5] == pytest.approx(0.7071067811865475)  # qy
    assert values[6] == 0.0  # qz
    assert values[7:10] == (0.1, 0.2, 0.3)  # velocity
    assert values[10:16] == (0.001, 0.002, 0.003, 0.01, 0.02, 0.03)  # biases


def test_parse_csv_file_state_wrong_field_count(tmp_path):
    row = GT_ROW0.rsplit(',', 1)[0]  # 16 fields
    path = write_csv(tmp_path / 'data.csv', [row])
    error = expect_error(parse_csv_file, path, GT_FIELD_COUNT, exit_code=3)
    assert 'expected 17 fields' in str(error)


# ---------------------------------------------------------------------------
# CLI entry point (main)
# ---------------------------------------------------------------------------

def test_main_valid_csv_returns_zero(tmp_path):
    path = write_csv(tmp_path / 'data.csv', [IMU_ROW0, IMU_ROW1])
    assert csv_parsing_main([path]) == 0


def test_main_missing_file_returns_two(tmp_path):
    assert csv_parsing_main([str(tmp_path / 'missing.csv')]) == 2


def test_main_malformed_csv_returns_three(tmp_path):
    path = write_csv(tmp_path / 'data.csv',
                     [f'{TS0},0.1,0.2,0.3'])  # 4 fields
    assert csv_parsing_main([path, '--field-count', str(IMU_FIELD_COUNT)]) == 3
