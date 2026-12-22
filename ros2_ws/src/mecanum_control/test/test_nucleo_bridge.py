"""Unit tests for the hardware-free logic in nucleo_bridge."""

import pathlib
import re

from ament_index_python.packages import get_package_share_directory
from mecanum_control.nucleo_bridge import (
    accel_to_m_s2,
    ACCEL_VARIANCE,
    BIAS_SAMPLES,
    command_goal,
    diagonal3,
    FIRMWARE_TICK,
    fresh_goal,
    gyro_bias,
    gyro_to_rad_s,
    GYRO_VARIANCE,
    integrate_angles,
    parse_four,
    parse_imu,
    parse_status,
    ramp_toward,
    WHEEL_JOINTS,
)
import pytest

ZEROS = [0.0, 0.0, 0.0, 0.0]
TARGET = [4.0, -4.0, 4.0, -4.0]


def test_parse_four_reads_padded_v_line():
    line = 'V,  +4.02,  -3.69,  +0.00,  +4.36'
    assert parse_four(line, 'V') == (4.02, -3.69, 0.0, 4.36)


def test_parse_four_reads_velocity_ack():
    assert parse_four('A,  +4.00,  +4.00,  -4.00,  +0.00', 'A') == (4.0, 4.0, -4.0, 0.0)


@pytest.mark.parametrize('line', [
    'V,1.0,2.0,3.0',
    'V,1.0,2.0,3.0,4.0,5.0',
    'V,1.0,2.0,x,4.0',
    'V,1.0,,3.0,4.0',
    'V,nan,0.0,0.0,0.0',
    'V,inf,0.0,0.0,0.0',
    '',
    'D,1.0,2.0,3.0,4.0',
])
def test_parse_four_rejects_bad_lines(line):
    assert parse_four(line, 'V') is None


def test_parse_four_ignores_gain_acks():
    assert parse_four('A,K,10.00', 'A') is None
    assert parse_four('A,I,100.00', 'A') is None


@pytest.mark.parametrize('line, state', [
    ('S,ARMED', 'ARMED'),
    ('S,DISARMED', 'DISARMED'),
    ('S,TIMEOUT', 'TIMEOUT'),
    ('S,armed', None),
    ('S,', None),
    ('V,1,2,3,4', None),
])
def test_parse_status(line, state):
    assert parse_status(line) == state


def test_no_command_yet_means_zeros():
    assert fresh_goal(TARGET, None, now=100.0, timeout=0.5) == ZEROS


def test_fresh_command_is_used():
    assert fresh_goal(TARGET, 100.0, now=100.4, timeout=0.5) == TARGET


def test_command_at_timeout_is_stale():
    assert fresh_goal(TARGET, 100.0, now=100.5, timeout=0.5) == ZEROS


def test_fresh_goal_returns_a_copy():
    goal = fresh_goal(TARGET, 100.0, now=100.1, timeout=0.5)
    goal[0] = 99.0
    assert TARGET[0] == 4.0


def test_disarmed_goal_is_zeros_even_with_a_fresh_command():
    assert command_goal(False, TARGET, 100.0, now=100.1, timeout=0.5) == ZEROS


def test_armed_goal_is_the_fresh_command():
    assert command_goal(True, TARGET, 100.0, now=100.1, timeout=0.5) == TARGET


def test_ramp_reaches_4_in_two_steps():
    goal = [4.0] * 4
    first = ramp_toward(ZEROS, goal, max_step=2.0, max_speed=41.9)
    assert first == [2.0] * 4
    assert ramp_toward(first, goal, max_step=2.0, max_speed=41.9) == goal


def test_ramp_handles_each_wheel_and_direction_separately():
    out = ramp_toward(ZEROS, [-4.0, 4.0, 4.0, -4.0], max_step=2.0, max_speed=41.9)
    assert out == [-2.0, 2.0, 2.0, -2.0]


def test_ramp_small_change_lands_exactly():
    assert ramp_toward([4.0] * 4, [4.5] * 4, max_step=2.0, max_speed=41.9) == [4.5] * 4


def test_ramp_clamps_to_max_speed():
    out = ramp_toward([41.0] * 4, [100.0] * 4, max_step=2.0, max_speed=41.9)
    assert out == pytest.approx([41.9] * 4)


def test_integrate_angles_is_speed_times_tick_times_lines():
    angles = [0.0] * 4
    for _ in range(50):  # one second of V lines
        angles = integrate_angles(angles, [10.0, -10.0, 0.0, 2.5], FIRMWARE_TICK)
    assert angles == pytest.approx([10.0, -10.0, 0.0, 2.5])


def test_integrate_angles_does_not_wrap():
    out = integrate_angles([6.0] * 4, [40.0] * 4, FIRMWARE_TICK)
    assert out == pytest.approx([6.8] * 4)  # past 2*pi, still counting up


def test_integrate_angles_leaves_input_unchanged():
    before = [1.0] * 4
    integrate_angles(before, [1.0] * 4, FIRMWARE_TICK)
    assert before == [1.0] * 4


def test_wheel_joints_match_urdf():
    share = pathlib.Path(get_package_share_directory('mecanum_description'))
    xacro = (share / 'urdf' / 'mecanum_robot.urdf.xacro').read_text()
    # The macro names each joint ${prefix}_wheel_joint; check both halves.
    assert '<joint name="${prefix}_wheel_joint"' in xacro
    prefixes = re.findall(r'<xacro:mecanum_wheel prefix="(\w+)"', xacro)
    assert tuple(p + '_wheel_joint' for p in prefixes) == WHEEL_JOINTS


# ----- IMU (8C) ---------------------------------------------------------------

def test_parse_imu_reads_m_line():
    assert parse_imu('M,-190,-10,16,240,210,9140') == (-190, -10, 16, 240, 210, 9140)


def test_parse_imu_reads_int16_limits():
    assert parse_imu('M,-32768,0,0,0,0,32767') == (-32768, 0, 0, 0, 0, 32767)


@pytest.mark.parametrize('line', [
    'M,-190,-10,16,240,210',
    'M,-190,-10,16,240,210,9140,1',
    'M,-190,-10,1x6,240,210,9140',
    'M,-190,-10,16.5,240,210,9140',
    'M,-190,-10,16,240,210,91409140',
    'V,-190,-10,16,240,210,9140',
    '',
])
def test_parse_imu_rejects_bad_lines(line):
    assert parse_imu(line) is None


def test_gyro_removes_bias_before_converting():
    assert gyro_to_rad_s(1000, 16) == pytest.approx(0.26220, abs=1e-5)
    assert gyro_to_rad_s(-1000, 16) == pytest.approx(-0.27073, abs=1e-5)


def test_gyro_reads_zero_at_the_bias():
    assert gyro_to_rad_s(16, 16) == 0.0


def test_accel_one_g_is_standard_gravity():
    assert accel_to_m_s2(8192) == pytest.approx(9.80665)


def test_bias_is_the_mean_of_each_axis():
    samples = [(-191, -10, 14), (-189, -11, 19), (-190, -9, 15), (-190, -10, 18)]
    assert gyro_bias(samples) == pytest.approx((-190.0, -10.0, 16.5))


def test_bias_rejects_a_bump():
    samples = [(-190, -10, 16)] * (BIAS_SAMPLES - 1) + [(-190, -10, 400)]
    assert gyro_bias(samples) is None


def test_bias_rejects_a_fast_steady_turn():
    # 10 deg/s is 655 counts, on top of a 16-count bias.
    assert gyro_bias([(-190, -10, 671)] * BIAS_SAMPLES) is None


def test_slow_steady_turn_passes_both_checks():
    # 3 deg/s looks exactly like bias. This is why the robot must stand
    # still at launch; the test keeps that limit visible.
    assert gyro_bias([(-190, -10, 213)] * BIAS_SAMPLES) == (-190.0, -10.0, 213.0)


# ----- Covariance (8E) --------------------------------------------------------

def test_diagonal3_fills_indices_0_4_8_only():
    cov = diagonal3(2.0)
    assert len(cov) == 9
    assert [i for i, v in enumerate(cov) if v != 0.0] == [0, 4, 8]
    assert cov[0] == cov[4] == cov[8] == 2.0


def test_imu_variances_are_never_zero():
    # Zero would make the EKF treat the gyro as perfect.
    assert GYRO_VARIANCE > 0.0
    assert ACCEL_VARIANCE > 0.0


def test_gyro_is_trusted_more_than_the_accelerometer():
    assert GYRO_VARIANCE < ACCEL_VARIANCE
