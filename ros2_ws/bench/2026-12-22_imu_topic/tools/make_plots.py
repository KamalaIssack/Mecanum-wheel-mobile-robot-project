#!/usr/bin/env python3
"""
Regenerate every plot in ../plots from the two bags in ../data.

Usage (from the repo root; no ROS needed):
    pip install matplotlib mcap-ros2-support
    python3 ros2_ws/bench/2026-12-22_imu_topic/tools/make_plots.py

Also prints the figures quoted in ../README.md, so the text and the plots
always come from the same numbers.

Style follows ros2_ws/bench/2026-11-18_hardware_launch/tools/make_plots.py:
10 inch wide figures, light grid, legend font 9, 120 dpi.
"""
import math
import os
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from mcap_ros2.reader import read_ros2_messages  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, '..', 'data')
PLOTS = os.path.join(HERE, '..', 'plots')
DPI = 120

GYRO = 'C2'
WHEELS = 'C4'

# From launch_console.txt: the gz bias the bridge measured and subtracted.
GZ_BIAS_COUNTS = 16.2
GYRO_COUNTS_PER_DPS = 65.5


def stamp(msg):
    """Return a header stamp in seconds."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw_deg(quat):
    """Return the heading of a planar quaternion in degrees."""
    return math.degrees(2.0 * math.atan2(quat.z, quat.w))


def load(name):
    """Return the IMU samples and the wheel heading of one bag."""
    path = os.path.join(DATA, name, name + '_0.mcap')
    imu_t, gz, az, odom_t, wheel_yaw = [], [], [], [], []
    for item in read_ros2_messages(path):
        msg = item.ros_msg
        if item.channel.topic == '/imu/data_raw':
            imu_t.append(stamp(msg))
            gz.append(math.degrees(msg.angular_velocity.z))
            az.append(msg.linear_acceleration.z)
        elif item.channel.topic == '/odom':
            odom_t.append(stamp(msg))
            wheel_yaw.append(yaw_deg(msg.pose.pose.orientation))
    t0 = imu_t[0]
    return {
        't': [t - t0 for t in imu_t], 'gz': gz, 'az': az,
        'odom_t': [t - t0 for t in odom_t],
        'wheel_yaw': [y - wheel_yaw[0] for y in wheel_yaw],
    }


def integrate(times, rates):
    """Return the running angle of a rate (deg/s) over its own stamps."""
    angle, out = 0.0, [0.0]
    for i in range(1, len(times)):
        angle += rates[i] * (times[i] - times[i - 1])
        out.append(angle)
    return out


def save(fig, name):
    """Write one figure to ../plots and report its size."""
    path = os.path.join(PLOTS, name)
    fig.tight_layout()
    fig.savefig(path, dpi=DPI)
    plt.close(fig)
    print(f'Saved {os.path.relpath(path)} ({os.path.getsize(path) // 1024} KB)')


def plot_still(bag):
    """Yaw rate at rest, and the heading error it adds up to."""
    t, gz = bag['t'], bag['gz']
    mean, sigma = statistics.mean(gz), statistics.stdev(gz)
    bias = GZ_BIAS_COUNTS / GYRO_COUNTS_PER_DPS
    angle = integrate(t, gz)
    raw_angle = integrate(t, [g + bias for g in gz])

    fig, (top, low) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    top.plot(t, gz, '.', color=GYRO, markersize=3, label='angular_velocity.z')
    top.axhspan(mean - sigma, mean + sigma, color='black', alpha=0.12,
                label=f'mean ± 1σ (σ = {sigma:.3f} deg/s)')
    top.axhline(0, color='black', linewidth=0.8)
    top.set_ylim(-0.2, 0.28)
    top.set_ylabel('yaw rate (deg/s)')
    top.set_title('Robot standing still for 59 s: gyro noise and the heading '
                  'error it adds up to, 2026-12-22')
    low.plot(t, raw_angle, color='C3', linestyle='--',
             label=f'if the {GZ_BIAS_COUNTS} count bias were left in')
    low.plot(t, angle, color=GYRO, label='as published, bias removed by the bridge')
    low.axhline(0, color='black', linewidth=0.8)
    low.set_ylabel('heading error (deg)')
    low.set_xlabel('time (s)')
    for ax in (top, low):
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper left', fontsize=9)
    save(fig, 'still_gyro_noise.png')

    rad = math.radians(sigma)
    print(f'still: n {len(gz)}, gz mean {mean:.4f} deg/s, sigma {rad:.6f} rad/s, '
          f'variance {rad ** 2:.2e}, heading {angle[-1]:.2f} deg after {t[-1]:.1f} s '
          f'({raw_angle[-1]:.1f} deg with the bias), az {statistics.mean(bag["az"]):.2f} m/s2')


def plot_intervals(bag):
    """Histogram of the time between two IMU messages."""
    t = bag['t']
    gaps = [1000.0 * (b - a) for a, b in zip(t, t[1:])]
    fig, ax = plt.subplots(figsize=(10, 4.5))
    ax.hist(gaps, bins=[0.5 * i for i in range(10, 91)], color=GYRO)
    ax.axvline(40, color='black', linewidth=1.0, linestyle='--')
    ax.text(39.6, 1.3, 'a lost message would land here', rotation=90, ha='right',
            va='bottom', fontsize=9)
    ax.set_yscale('log')
    ax.set_xlabel('time between two /imu/data_raw messages (ms)')
    ax.set_ylabel('messages (log scale)')
    ax.set_title('IMU message timing over 59 s: no gap above 30 ms, 2026-12-22')
    ax.grid(True, alpha=0.3)
    ax.set_axisbelow(True)
    save(fig, 'imu_intervals.png')
    near = [sum(1 for g in gaps if c - 5 <= g < c + 5) for c in (10, 20, 30, 40)]
    print(f'intervals: mean {statistics.mean(gaps):.2f} ms = '
          f'{1000 / statistics.mean(gaps):.2f} Hz, near 10/20/30/40 ms: {near}, '
          f'longest {max(gaps):.1f} ms')


def plot_turn(bag):
    """Hand turn: yaw rate, and the angle from the gyro and the wheels."""
    t, gz = bag['t'], bag['gz']
    angle = integrate(t, gz)
    fig, (top, low) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    top.plot(t, gz, color=GYRO, linewidth=1.2, label='gyro angular_velocity.z')
    top.set_ylabel('yaw rate (deg/s), left +')
    top.set_title('Turned by hand about 90° left and back, wheels not rolling, 2026-12-22')
    low.plot(t, angle, color=GYRO, label='gyro, integrated')
    low.plot(bag['odom_t'], bag['wheel_yaw'], color=WHEELS, linestyle='--',
             label='/odom (wheels only)')
    low.axhline(90, color='black', linewidth=0.8, linestyle=':')
    low.text(0.2, 92, '90°, judged by eye', fontsize=9)
    low.set_ylabel('heading (deg), left +')
    low.set_xlabel('time (s)')
    low.set_ylim(-15, 108)
    for ax in (top, low):
        ax.axhline(0, color='black', linewidth=0.8)
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper right', fontsize=9)
    save(fig, 'hand_turn.png')
    print(f'turn: highest {max(angle):.2f}, final {angle[-1]:.2f} deg, '
          f'peak rate {max(abs(g) for g in gz):.1f} deg/s, '
          f'wheels {max(abs(y) for y in bag["wheel_yaw"]):.2f} deg')


def main():
    """Load both bags once and draw every plot."""
    os.makedirs(PLOTS, exist_ok=True)
    still = load('imu_still')
    plot_still(still)
    plot_intervals(still)
    plot_turn(load('imu_turn'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
