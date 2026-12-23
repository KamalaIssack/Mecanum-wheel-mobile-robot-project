#!/usr/bin/env python3
"""Draw ../plots/gil_test.png from ../data/gil_test.txt.

Usage (from the repo root; needs matplotlib, no ROS):
    python3 ros2_ws/bench/2026-12-23_heartbeat_process/tools/make_plot.py
"""
import os
import re

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LINE = re.compile(r'(\w+)\s+took\s+(\d+) ms.*gap\s+(\d+) ms')


def main():
    """Read the ten calls and draw their length beside the longest gap."""
    with open(os.path.join(HERE, '..', 'data', 'gil_test.txt')) as f:
        calls = [m.groups() for m in map(LINE.search, f) if m]
    took = [int(c[1]) for c in calls]
    gap = [int(c[2]) for c in calls]
    x = range(len(calls))
    w = 0.38

    fig, ax = plt.subplots(figsize=(10, 4.8))
    a = ax.bar([i - w / 2 for i in x], took, w, color='0.72',
               label='Length of the call')
    b = ax.bar([i + w / 2 for i in x], gap, w, color='C3',
               label='Longest silence of the second thread')
    ax.bar_label(a, fontsize=8, padding=2)
    ax.bar_label(b, fontsize=8, padding=2)
    ax.set_xticks(list(x), ['%s\n%d' % (c[0] + '()', i % 5 + 1)
                            for i, c in enumerate(calls)])
    ax.set_ylabel('Time [ms]')
    ax.set_ylim(0, 440)
    ax.set_title('publish() silences the other thread for the whole call, '
                 'sleep() does not')
    ax.grid(axis='y', alpha=0.3)
    ax.set_axisbelow(True)
    ax.legend(fontsize=9, loc='upper left')
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, '..', 'plots', 'gil_test.png'), dpi=120)


if __name__ == '__main__':
    main()
