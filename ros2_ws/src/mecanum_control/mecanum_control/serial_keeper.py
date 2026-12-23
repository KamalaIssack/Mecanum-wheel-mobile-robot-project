"""
Serial keeper: owns the Nucleo's USB port and keeps the heartbeat going.

nucleo_bridge starts this as a separate process and talks to it in the same
text lines the Nucleo uses, over stdin and stdout. It must stay a separate
process, and free of rclpy: rclpy's publish() holds Python's GIL, so a
publish() stuck in DDS (about 320 ms, HB1) also stops every other thread of
the bridge, longer than the firmware's 300 ms watchdog allows (HB3, 23 Dec
2026).

Bridge to Nucleo: a C line is stored as the goal, and one ramped C line is
sent every period. Any other line is passed on at once.
Nucleo to bridge: every byte is passed on unchanged, after one READY line.

The heartbeat must not keep the board armed for a dead bridge. After
SLOW_AFTER seconds without a C line from the bridge the wheels ramp to zero;
after DISARM_AFTER seconds, or when the bridge exits, the keeper sends E,0
and exits.
"""

import math
import os
import select
import signal
import sys
import time

import serial

# A DDS stall lasts about 0.32 s, so it must pass below SLOW_AFTER.
SLOW_AFTER = 0.5  # s
DISARM_AFTER = 1.0  # s

# First line to the bridge, once the port is open.
READY = 'KEEPER,READY'

ZEROS = [0.0, 0.0, 0.0, 0.0]


def parse_four(line, tag):
    """Return the four numbers of a '<tag>,a,b,c,d' line, or None if malformed."""
    parts = line.split(',')
    # Five fields also rejects the gain acks A,K,<kp> and A,I,<ki>, so they
    # are never counted as velocity acks.
    if len(parts) != 5 or parts[0] != tag:
        return None
    try:
        values = tuple(float(p) for p in parts[1:])
    except ValueError:
        return None
    # float() accepts 'nan' and 'inf'; neither is ever a real speed.
    if not all(math.isfinite(v) for v in values):
        return None
    return values


def ramp_toward(sent, goal, max_step, max_speed):
    """Move each wheel from sent toward goal by at most max_step per call."""
    out = []
    for s, g in zip(sent, goal):
        # The firmware drops a whole C line if any value exceeds 42 rad/s.
        g = max(-max_speed, min(max_speed, g))
        step = max(-max_step, min(max_step, g - s))
        out.append(s + step)
    return out


def split_lines(buf):
    """Return (complete lines as text, unfinished rest as bytes)."""
    *raw_lines, rest = buf.split(b'\n')
    return [raw.decode('ascii', 'replace').strip() for raw in raw_lines], rest


class Heartbeat:
    """Decide what the Nucleo is sent. No I/O and no clock, so it is testable."""

    def __init__(self, max_step, max_speed):
        """Start disarmed, with no goal and the ramp at zero."""
        self.max_step = max_step
        self.max_speed = max_speed
        self.goal = None
        self.goal_time = None
        self.sent = list(ZEROS)  # last value sent: the ramp's starting point
        self.armed = False

    def on_bridge_line(self, line, now):
        """Store a C line; return any other line, to be passed on."""
        if line.startswith('C,'):
            goal = parse_four(line, 'C')
            # A garbled line does not count as a sign of life.
            if goal is not None:
                self.goal = goal
                self.goal_time = now
            return None
        if line == 'E,1':
            self.armed = True
            self.goal_time = now
        elif line == 'E,0':
            self.armed = False
        return line

    def silence(self, now):
        """Return the seconds since the bridge's last sign of life."""
        return 0.0 if self.goal_time is None else now - self.goal_time

    def bridge_lost(self, now):
        """Return True once an armed board has had no bridge for DISARM_AFTER."""
        # A disarmed board cannot move, and start-up may legitimately be slow.
        return self.armed and self.silence(now) >= DISARM_AFTER

    def next_line(self, now):
        """Return the next ramped C line, or None before the first goal."""
        if self.goal is None:
            return None
        goal = ZEROS if self.silence(now) >= SLOW_AFTER else self.goal
        self.sent = ramp_toward(self.sent, goal, self.max_step, self.max_speed)
        return 'C,%.3f,%.3f,%.3f,%.3f' % tuple(self.sent)


def run(port, heartbeat, period):
    """Carry lines both ways until one side is lost; return the reason."""
    bridge_in = sys.stdin.fileno()
    bridge_out = sys.stdout.fileno()
    # A frozen bridge stops reading. Drop its telemetry rather than block here.
    os.set_blocking(bridge_out, False)
    buf = b''
    next_beat = time.monotonic()

    while True:
        wait = max(0.0, next_beat - time.monotonic())
        ready, _, _ = select.select([bridge_in, port], [], [], wait)

        if bridge_in in ready:
            data = os.read(bridge_in, 4096)
            if not data:  # end of file: the bridge closed the pipe or died
                return 'bridge closed'
            lines, buf = split_lines(buf + data)
            for line in lines:
                forward = heartbeat.on_bridge_line(line, time.monotonic())
                if forward is not None:
                    port.write((forward + '\n').encode('ascii'))

        if port in ready:
            data = port.read(port.in_waiting or 1)
            try:
                os.write(bridge_out, data)
            except BlockingIOError:
                pass

        now = time.monotonic()
        if heartbeat.bridge_lost(now):
            return 'bridge silent for %.1f s, disarming' % heartbeat.silence(now)
        if now >= next_beat:
            line = heartbeat.next_line(now)
            if line is not None:
                port.write((line + '\n').encode('ascii'))
            next_beat = now + period


def main():
    """Run with: port baud period max_step max_speed. Always end disarmed."""
    # Ctrl-C reaches the whole process group. The keeper has to outlive the
    # bridge to disarm the board, so it stops when the pipe closes instead.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    name, baud = sys.argv[1], int(sys.argv[2])
    period, max_step, max_speed = (float(a) for a in sys.argv[3:6])

    # SerialException is a subclass of OSError.
    try:
        port = serial.Serial(name, baud, timeout=0, write_timeout=0.2)
    except OSError as err:
        print('serial_keeper: cannot open %s: %s' % (name, err), file=sys.stderr)
        return 1

    exit_code = 0
    try:
        time.sleep(0.2)  # port settle, as in the bench tools
        port.reset_input_buffer()
        print(READY, flush=True)
        reason = run(port, Heartbeat(max_step, max_speed), period)
    except OSError as err:
        reason = 'link lost (%s): is the USB cable connected?' % err
        exit_code = 1
    if reason != 'bridge closed':
        print('serial_keeper: ' + reason, file=sys.stderr)

    try:
        port.write(b'C,0,0,0,0\nE,0\n')
        time.sleep(0.05)  # let the bytes leave before the port closes
        port.close()
    except OSError:
        # Port already gone: the firmware watchdog disarms the board 300 ms
        # after the last command.
        pass
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
