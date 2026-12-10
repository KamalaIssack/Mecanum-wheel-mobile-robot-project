#!/usr/bin/env python3
"""Summarise the four launch-loop console logs of the 9 Dec 2026 session.

Usage (from the repo root; standard library only, no ROS needed):
    python3 ros2_ws/bench/2026-12-09_bridge_heartbeat/tools/summarise_logs.py

Prints one table per loop: every slow publish() with its stall onset, every
late heartbeat, every watchdog trip, and the totals. For the fix loop it
prints how many runs armed and the time from 'ready' to 'armed'.

Times are the bridge's own log times (epoch seconds in brackets on each line).
The reference time of a run is the end of the start-up handshake:
- instrumented loops: 'nucleo_bridge armed on ...', logged straight after the
  handshake, because that version still sent E,1 inside it;
- fix loop: 'nucleo_bridge ready on ...', logged at the same point.

A slow-publish line is logged when publish() returns, so the stall began N ms
before its log time: onset = (log time - N ms) - reference time.
"""
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, '..', 'data')

# (file, label used in tables and plots, short description)
LOOPS = (
    ('loop1_console.txt', 'Recorder on (sync)',
     'loop 1: bag recorder on, Fast DDS synchronous publishing'),
    ('loop2_console.txt', 'Recorder off (sync)',
     'loop 2: bag recorder off, Fast DDS synchronous publishing'),
    ('loop4_console.txt', 'Fast DDS async',
     'loop 4: bag recorder off, RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS'),
    ('fix_console.txt', 'Fix: arm_delay 5 s',
     'fix: arm_delay 5.0 s, synchronous, bag recorder off, no instrumentation'),
)

RUN = re.compile(r'^=== run (\d+) (\d\d:\d\d:\d\d) ===')
# Every node line carries the log time in epoch seconds, e.g.
# [nucleo_bridge-2] [WARN] [1796823998.927442568] [nucleo_bridge]: ...
BRIDGE = re.compile(r'^\[nucleo_bridge-\d+\] \[\w+\] \[(\d+\.\d+)\] \[nucleo_bridge\]: (.*)$')
SLOW_PUBLISH = re.compile(r'^HB1 slow publish (\S+): (\d+) ms')
SLOW_WRITE = re.compile(r'^HB1 slow write ')
SLOW_GC = re.compile(r'^HB1 slow garbage collection: (\d+) ms')
LATE_BEAT = re.compile(r'^HB1 late heartbeat: (\d+) ms')
TRIP = 'Nucleo watchdog fired'
# Launch prints this when the timeout command sends SIGINT; anything after it
# in the same run happens during shutdown, after the executor stopped spinning.
SIGINT = '[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)'


def new_run(number, clock):
    """Return an empty record for one launch."""
    return {
        'run': number, 'clock': clock,
        'ref': None,        # epoch s: end of the handshake
        'armed': None,      # epoch s: 'nucleo_bridge armed' (fix loop only)
        'stalls': [],       # (topic, length ms, onset s after ref)
        'late_beats': [],   # ms between two heartbeats
        'trips': 0,
        'slow_writes': 0,
        'gc': [],           # (length ms, logged after SIGINT?)
        'stopping': False,  # SIGINT seen in this run
    }


def parse(path):
    """Return the list of runs in one console log."""
    runs = []
    run = None
    with open(path) as f:
        for raw in f:
            line = raw.rstrip('\n')
            m = RUN.match(line)
            if m:
                run = new_run(int(m.group(1)), m.group(2))
                runs.append(run)
                continue
            if run is None:
                continue
            if line.startswith(SIGINT):
                run['stopping'] = True
                continue
            m = BRIDGE.match(line)
            if not m:
                continue
            t, msg = float(m.group(1)), m.group(2)
            if msg.startswith('nucleo_bridge armed on '):
                run['ref'] = t
            elif msg.startswith('nucleo_bridge ready on '):
                run['ref'] = t
            elif msg == 'nucleo_bridge armed':
                run['armed'] = t
            elif msg.startswith(TRIP):
                run['trips'] += 1
            elif SLOW_WRITE.match(msg):
                run['slow_writes'] += 1
            elif SLOW_PUBLISH.match(msg):
                topic, ms = SLOW_PUBLISH.match(msg).groups()
                ms = int(ms)
                onset = (t - ms / 1000.0) - run['ref']
                run['stalls'].append((topic, ms, onset))
            elif LATE_BEAT.match(msg):
                run['late_beats'].append(int(LATE_BEAT.match(msg).group(1)))
            elif SLOW_GC.match(msg):
                run['gc'].append((int(SLOW_GC.match(msg).group(1)), run['stopping']))
    return runs


def load_all():
    """Return [(file, label, description, runs), ...] for every loop."""
    return [(name, label, desc, parse(os.path.join(DATA, name)))
            for name, label, desc in LOOPS]


def report(name, desc, runs):
    """Print the table and totals for one loop."""
    print('=' * 78)
    print('%s (%s)' % (name, desc))
    print('=' * 78)
    print('%-4s %-9s %-15s %10s %10s %12s %5s' % (
        'run', 'started', 'topic', 'stall ms', 'onset s', 'late beat ms', 'trip'))
    for r in runs:
        # A stall is printed next to the late heartbeat it caused; each loop
        # has at most one of each per run, so they pair up by position.
        n = max(len(r['stalls']), len(r['late_beats']), r['trips'])
        for i in range(n):
            topic, ms, onset = r['stalls'][i] if i < len(r['stalls']) else ('-', None, None)
            beat = r['late_beats'][i] if i < len(r['late_beats']) else None
            print('%-4d %-9s %-15s %10s %10s %12s %5s' % (
                r['run'], r['clock'], topic,
                '-' if ms is None else ms,
                '-' if onset is None else '%.3f' % onset,
                '-' if beat is None else beat,
                'yes' if i < r['trips'] else 'no'))

    stalls = [s for r in runs for s in r['stalls']]
    trips = sum(r['trips'] for r in runs)
    print()
    print('runs %d, trips %d, stalls %d, slow writes %d' % (
        len(runs), trips, len(stalls), sum(r['slow_writes'] for r in runs)))
    if stalls:
        print('stall length %d to %d ms, onset %.3f to %.3f s after the handshake' % (
            min(s[1] for s in stalls), max(s[1] for s in stalls),
            min(s[2] for s in stalls), max(s[2] for s in stalls)))
    gc = [g for r in runs for g in r['gc']]
    if gc:
        print('slow garbage collections %d (%d to %d ms), %d of them after SIGINT' % (
            len(gc), min(g[0] for g in gc), max(g[0] for g in gc),
            sum(1 for g in gc if g[1])))
    armed = [r['armed'] - r['ref'] for r in runs if r['armed'] is not None]
    if armed:
        print("runs that logged 'nucleo_bridge armed': %d of %d" % (len(armed), len(runs)))
        print("'ready on' to 'armed': %.3f to %.3f s" % (min(armed), max(armed)))
    print()


def main():
    """Print every loop's table, then one line of totals per loop."""
    loops = load_all()
    for name, _label, desc, runs in loops:
        report(name, desc, runs)
    print('Totals')
    for name, label, _desc, runs in loops:
        print('  %-20s %-22s runs %2d, trips %d, stalls %d' % (
            name, label, len(runs), sum(r['trips'] for r in runs),
            sum(len(r['stalls']) for r in runs)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
