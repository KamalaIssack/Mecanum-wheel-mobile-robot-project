#!/usr/bin/env python3
"""Find holes in /wheel_speeds and /odom around one watchdog trip in a bag.

Usage (ROS 2 sourced):
    python3 find_gaps.py <bag_dir> <armed_epoch> <trip_logged_epoch>

The two epochs come from the bridge's log lines 'nucleo_bridge armed on ...'
and 'Nucleo watchdog fired ...'. Times are bag receive times, printed
relative to arming.

nucleo_bridge publishes /wheel_speeds from the same single thread that sends
the heartbeat, so a hole there means that thread stopped. /odom comes from a
separate process, so a hole in both at once points at something system-wide
(a clock step, the whole Pi, or the recorder) instead.

Used on 9 Dec 2026 (HB1) on the 18 Nov bag e4_demo_take1: trip B showed a
345 ms hole in /wheel_speeds while /odom stayed at 20 ms.
"""
import sys

import rosbag2_py

TOPICS = ('/wheel_speeds', '/odom')
HOLE = 0.060  # s: three 50 Hz periods; the watchdog needs 0.300 s
MARGIN = 1.0  # s of context before arming and after the trip


def receive_times(bag_dir, t_from, t_to):
    """Return {topic: [receive time in s, ...]} for TOPICS in [t_from, t_to]."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))

    times = {topic: [] for topic in TOPICS}
    while reader.has_next():
        # Only arrival times matter, so the messages are never deserialised.
        topic, _raw, stamp_ns = reader.read_next()
        t = stamp_ns * 1e-9
        if t < t_from:
            continue
        if t > t_to:
            break  # the reader returns messages in time order
        times[topic].append(t)
    return times


def find_holes(times, hole):
    """Return [(start, length), ...] for every gap longer than hole seconds."""
    return [(a, b - a) for a, b in zip(times, times[1:]) if b - a > hole]


def main():
    if len(sys.argv) != 4:
        print(__doc__)
        return 1
    bag_dir = sys.argv[1]
    armed = float(sys.argv[2])
    logged = float(sys.argv[3])

    # The bridge reads S,TIMEOUT in read_serial, so if its thread was stalled
    # the log line comes late: the real trip is at or before this time.
    print('armed at +0.000 s, trip logged at %+.3f s (the trip itself can be '
          'earlier)' % (logged - armed))

    times = receive_times(bag_dir, armed - MARGIN, logged + MARGIN)

    for topic in TOPICS:
        t = times[topic]
        print()
        print('%s: %d messages in the window' % (topic, len(t)))
        if not t:
            print('  none (not recorded, or not yet discovered by the recorder)')
            continue
        print('  first at %+.3f s, last at %+.3f s' % (t[0] - armed, t[-1] - armed))
        holes = find_holes(t, HOLE)
        if not holes:
            print('  no gap longer than %.0f ms' % (HOLE * 1000))
        for start, length in holes:
            print('  gap of %4.0f ms starting at %+.3f s' % (length * 1000, start - armed))
        longest = max((b - a for a, b in zip(t, t[1:])), default=0.0)
        print('  longest gap: %.0f ms' % (longest * 1000))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
