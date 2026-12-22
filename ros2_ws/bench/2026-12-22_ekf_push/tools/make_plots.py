#!/usr/bin/env python3
"""
Regenerate every plot in ../plots from the three bags in ../data.

Usage (from the repo root; no ROS needed):
    pip install matplotlib mcap-ros2-support
    python3 ros2_ws/bench/2026-12-22_ekf_push/tools/make_plots.py

Also prints the figures quoted in ../README.md, so the text and the plots
always come from the same numbers. Positions are relative to the robot's
pose at the first message of each bag.

Style follows ros2_ws/bench/2026-11-18_hardware_launch/tools/make_plots.py:
10 inch wide figures, light grid, legend font 9, 120 dpi. Each source keeps
one colour and one line style in every plot.
"""
import bisect
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from mcap_ros2.reader import read_ros2_messages  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, '..', 'data')
PLOTS = os.path.join(HERE, '..', 'plots')
DPI = 120

WHEELS = {'color': 'C4', 'linestyle': '--', 'label': '/odom (wheels only)'}
GYRO = {'color': 'C2', 'linestyle': ':', 'linewidth': 2.0, 'label': 'gyro only, integrated'}
EKF = {'color': 'black', 'linestyle': '-', 'linewidth': 1.3, 'label': '/odometry/filtered (EKF)'}

WHEEL_RADIUS = 0.0483   # m
FIRMWARE_TICK = 0.02    # s, the tick the firmware assumes in its speeds


def stamp(msg):
    """Return a header stamp in seconds."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def relative(rows):
    """Return (t, x mm, y mm, heading deg) lists relative to the first row."""
    x0, y0, a0 = rows[0][1:]
    out = ([], [], [], [])
    for t, x, y, a in rows:
        dx, dy = x - x0, y - y0
        out[0].append(t)
        out[1].append(1000.0 * (dx * math.cos(a0) + dy * math.sin(a0)))
        out[2].append(1000.0 * (dy * math.cos(a0) - dx * math.sin(a0)))
        out[3].append(math.degrees(math.atan2(math.sin(a - a0), math.cos(a - a0))))
    return out


def load(name):
    """Read one bag into wheel, EKF and gyro series on a common time axis."""
    path = os.path.join(DATA, name, name + '_0.mcap')
    odom, ekf, gyro_t, gyro, tf_count = [], [], [], [], 0
    forward, forward_max, ticks = 0.0, 0.0, []
    angle, last = 0.0, None
    for item in read_ros2_messages(path):
        topic, msg = item.channel.topic, item.ros_msg
        if topic in ('/odom', '/odometry/filtered'):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            row = (stamp(msg), p.x, p.y, 2.0 * math.atan2(q.z, q.w))
            (odom if topic == '/odom' else ekf).append(row)
        elif topic == '/imu/data_raw':
            t = stamp(msg)
            angle += math.degrees(msg.angular_velocity.z) * (t - last) if last else 0.0
            last = t
            gyro_t.append(t)
            gyro.append(angle)
        elif topic == '/wheel_speeds':
            # Speed x the assumed tick is the exact encoder angle of that
            # tick, whatever the Nucleo's clock does.
            speed = msg.front_left + msg.front_right + msg.rear_left + msg.rear_right
            forward += WHEEL_RADIUS / 4.0 * speed * FIRMWARE_TICK
            forward_max = max(forward_max, forward)
            ticks.append(item.log_time_ns * 1e-9)
        elif topic == '/tf':
            tf_count += sum(1 for f in msg.transforms
                            if f.header.frame_id == 'odom' and f.child_frame_id == 'base_link')
    t0 = gyro_t[0]
    bag = {'wheels': relative(odom), 'ekf': relative(ekf),
           'gyro': ([t - t0 for t in gyro_t], gyro)}
    for key in ('wheels', 'ekf'):
        bag[key][0][:] = [t - t0 for t in bag[key][0]]
    seconds = bag['ekf'][0][-1] - bag['ekf'][0][0]
    print(f'{name}: {seconds:.1f} s, odom->base_link {tf_count / seconds:.1f} per s, '
          f'Nucleo tick rate {(len(ticks) - 1) / (ticks[-1] - ticks[0]):.2f} Hz, '
          f'encoder-count distance {1000 * forward_max:.1f} mm')
    return bag


def value(series, column, t):
    """Return one column of a series at time t (next sample)."""
    i = min(bisect.bisect_left(series[0], t), len(series[0]) - 1)
    return series[column][i]


def save(fig, name):
    """Write one figure to ../plots and report its size."""
    path = os.path.join(PLOTS, name)
    fig.tight_layout()
    fig.savefig(path, dpi=DPI)
    plt.close(fig)
    print(f'Saved {os.path.relpath(path)} ({os.path.getsize(path) // 1024} KB)')


def draw_heading(ax, bag):
    """Draw the three headings on one axis."""
    ax.plot(bag['wheels'][0], bag['wheels'][3], **WHEELS)
    ax.plot(*bag['gyro'], **GYRO)
    ax.plot(bag['ekf'][0], bag['ekf'][3], **EKF)
    ax.set_ylabel('heading (deg), left +')


def plot_push(bag, title, name, band=None, limits=None):
    """Distance along the line, and heading, for one push."""
    fig, (top, low) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    if band:
        top.axhspan(*band, color='C1', alpha=0.35, label='marker position by eye, 960 to 980 mm')
    # Wide and pale, because the EKF line lies exactly on top of it.
    top.plot(bag['wheels'][0], bag['wheels'][1], color=WHEELS['color'], linewidth=6,
             alpha=0.4, label=WHEELS['label'])
    top.plot(bag['ekf'][0], bag['ekf'][1], **EKF)
    top.set_ylabel('distance forward, x (mm)')
    top.set_title(title)
    draw_heading(low, bag)
    low.set_xlabel('time (s)')
    if limits:
        low.set_xlim(*limits)
    for ax in (top, low):
        ax.axhline(0, color='black', linewidth=0.8)
        ax.grid(True, alpha=0.3)
        ax.legend(loc='center right' if ax is top else 'upper right', fontsize=9)
    save(fig, name)
    for key in ('wheels', 'ekf'):
        t, x, y, a = bag[key]
        print(f'  {key:6s} farthest {max(x):.1f} mm, end x {x[-1]:.1f} mm, '
              f'y {y[-1]:.1f} mm, heading {a[-1]:.2f} deg')
    print(f'  gyro   end heading {bag["gyro"][1][-1]:.2f} deg')


def plot_turn(bag, hold):
    """Heading during the 90 degree turn, and how far each source is from the gyro."""
    fig, (top, low) = plt.subplots(2, 1, figsize=(10, 7.5), sharex=True,
                                   gridspec_kw={'height_ratios': [2, 1]})
    draw_heading(top, bag)
    top.axvspan(*hold, color='C1', alpha=0.15, label='held still at about 90° (by eye)')
    top.set_title('Turned by hand 90° left and back on the floor: the wheels miss 15°, '
                  '2026-12-22')
    for key, style in (('wheels', WHEELS), ('ekf', EKF)):
        t, a = bag[key][0], bag[key][3]
        diff = [v - value(bag['gyro'], 1, s) for s, v in zip(t, a)]
        low.plot(t, diff, color=style['color'], linestyle=style['linestyle'],
                 label=style['label'])
    low.axvspan(*hold, color='C1', alpha=0.15)
    low.set_ylabel('difference from\nthe gyro (deg)')
    low.set_xlabel('time (s)')
    for ax in (top, low):
        ax.axhline(0, color='black', linewidth=0.8)
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper right' if ax is top else 'lower right', fontsize=9)
    save(fig, 'turn_90.png')

    mid, end = sum(hold) / 2.0, bag['ekf'][0][-1]
    g, w, e = (value(bag['gyro'], 1, mid), value(bag['wheels'], 3, mid),
               value(bag['ekf'], 3, mid))
    g2, w2, e2 = (value(bag['gyro'], 1, end), value(bag['wheels'], 3, end),
                  value(bag['ekf'], 3, end))
    print(f'  held: gyro {g:.2f}, wheels {w:.2f}, EKF {e:.2f} deg; '
          f'EKF weight on the wheels {100 * (g - e) / (g - w):.1f} %')
    print(f'  end:  gyro {g2:.2f}, wheels {w2:.2f}, EKF {e2:.2f} deg; '
          f'way back: gyro {g2 - g:.2f}, wheels {w2 - w:.2f}')
    print(f'  wheels/gyro ratio: out {w / g:.3f}, back {(w2 - w) / (g2 - g):.3f}')


def main():
    """Load each bag once and draw every plot."""
    os.makedirs(PLOTS, exist_ok=True)
    plot_push(load('push_1m'),
              'First push: the front wheels, not the middle, stopped at 1000 mm, 2026-12-22',
              'push_1m.png')
    plot_push(load('push_1m_marker'),
              'Second push, with a marker on the middle of the robot, 2026-12-22',
              'push_1m_marker.png', band=(960, 980))
    plot_turn(load('turn_90'), hold=(33.0, 50.0))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
