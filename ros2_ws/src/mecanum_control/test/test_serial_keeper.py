"""Unit tests for the serial keeper, plus one run of the real process."""

import os
import pty
import subprocess
import sys
import time
import tty

from mecanum_control.serial_keeper import (
    Heartbeat,
    parse_four,
    ramp_toward,
    split_lines,
)
import pytest

ZEROS = [0.0, 0.0, 0.0, 0.0]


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


def test_split_lines_keeps_the_unfinished_rest():
    assert split_lines(b'E,1\r\nC,1,2') == (['E,1'], b'C,1,2')


# ----- Heartbeat --------------------------------------------------------------

def armed_at_5():
    """Return a Heartbeat armed at t = 10.0 s, already sending 5 rad/s."""
    beat = Heartbeat(max_step=2.0, max_speed=41.9)
    beat.on_bridge_line('E,1', 10.0)
    beat.on_bridge_line('C,5,5,5,5', 10.0)
    beat.sent = [5.0] * 4
    return beat


def test_no_heartbeat_before_the_first_goal():
    assert Heartbeat(2.0, 41.9).next_line(10.0) is None


def test_only_c_lines_are_kept_back():
    beat = Heartbeat(2.0, 41.9)
    assert beat.on_bridge_line('C,1,1,1,1', 10.0) is None
    for line in ('E,1', 'E,0', 'K,10.00', 'I,100.00'):
        assert beat.on_bridge_line(line, 10.0) == line


def test_a_320_ms_stall_changes_nothing():
    beat = armed_at_5()
    for now in (10.1, 10.2, 10.33, 10.42):
        assert beat.next_line(now) == 'C,5.000,5.000,5.000,5.000'
        assert not beat.bridge_lost(now)


def test_half_a_second_of_silence_ramps_to_zero():
    beat = armed_at_5()
    speeds = [beat.next_line(now).split(',')[1] for now in (10.5, 10.6, 10.7)]
    assert speeds == ['3.000', '1.000', '0.000']


def test_one_second_of_silence_means_disarm():
    beat = armed_at_5()
    assert not beat.bridge_lost(10.9)
    assert beat.bridge_lost(11.0)


def test_a_disarmed_board_waits_for_a_slow_bridge():
    beat = armed_at_5()
    beat.on_bridge_line('E,0', 10.1)
    assert not beat.bridge_lost(60.0)


@pytest.mark.parametrize('line', ['C,nan,0,0,0', 'C,1,2,3', 'C,x,0,0,0'])
def test_a_garbled_goal_is_not_a_sign_of_life(line):
    beat = armed_at_5()
    beat.on_bridge_line(line, 10.9)
    assert beat.bridge_lost(11.0)


# ----- The real process, on a pseudo-terminal instead of the Nucleo -----------

def test_keeper_disarms_when_the_bridge_goes_silent():
    board, port = pty.openpty()
    tty.setraw(port)
    keeper = subprocess.Popen(
        [sys.executable, '-m', 'mecanum_control.serial_keeper',
         os.ttyname(port), '115200', '0.1', '2.0', '41.9'],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, bufsize=0)
    try:
        keeper.stdin.write(b'E,1\nC,5,5,5,5\n')
        # stdin stays open: the bridge is frozen, not gone.
        assert keeper.wait(timeout=10) == 0
        assert b'bridge silent' in keeper.stderr.read()
        time.sleep(0.1)
        lines = os.read(board, 4096).decode().split()
        assert lines[0] == 'E,1'
        assert 'C,5.000,5.000,5.000,5.000' in lines
        assert lines[-2:] == ['C,0,0,0,0', 'E,0']
    finally:
        keeper.kill()
        keeper.stdin.close()
        keeper.stdout.close()
        keeper.stderr.close()
        os.close(port)
        os.close(board)
