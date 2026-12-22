#!/usr/bin/env python3
"""
Print the wheel-only and EKF poses of one bag side by side.

Usage (needs a sourced ROS 2 Jazzy environment):
    python3 compare_odom.py <bag_dir>

Used on the bench on 2026-12-22, right after each recording. x is forward,
y is left, both relative to the pose at the first message of the bag.
"""
import math
import sys
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
r = SequentialReader()
r.open(StorageOptions(uri=sys.argv[1], storage_id="mcap"), ConverterOptions("cdr", "cdr"))
names = {"/odom": "wheels", "/odometry/filtered": "EKF"}
start, now, far = {}, {}, {"wheels": 0.0, "EKF": 0.0}
t0, next_print = None, 0.0
print("time s | wheels: x mm   y mm  deg | EKF: x mm   y mm  deg")
while r.has_next():
    topic, data, stamp = r.read_next()
    t0 = stamp if t0 is None else t0
    t = (stamp - t0) * 1e-9
    if topic not in names:
        continue
    m = deserialize_message(data, Odometry)
    p, q, n = m.pose.pose.position, m.pose.pose.orientation, names[topic]
    a = 2.0 * math.atan2(q.z, q.w)
    x0, y0, a0 = start.setdefault(n, (p.x, p.y, a))
    dx, dy = p.x - x0, p.y - y0
    x = 1000.0 * (dx * math.cos(a0) + dy * math.sin(a0))
    y = 1000.0 * (dy * math.cos(a0) - dx * math.sin(a0))
    d = math.degrees(math.atan2(math.sin(a - a0), math.cos(a - a0)))
    now[n] = (x, y, d)
    far[n] = x if abs(x) > abs(far[n]) else far[n]
    if len(now) == 2 and t >= next_print:
        print("%6.1f |  %9.1f %7.1f %6.2f | %9.1f %7.1f %6.2f" % ((t,) + now["wheels"] + now["EKF"]))
        next_print += 4.0
for n in ("wheels", "EKF"):
    print("%-6s farthest x %.1f mm, final x %.1f mm, y %.1f mm, heading %.2f deg" % ((n, far[n]) + now[n]))
