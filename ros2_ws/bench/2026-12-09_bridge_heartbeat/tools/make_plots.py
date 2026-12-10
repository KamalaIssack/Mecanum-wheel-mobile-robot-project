#!/usr/bin/env python3
"""Regenerate every plot in ../plots from the console logs in ../data.

Usage (from the repo root; needs matplotlib, no ROS):
    python3 ros2_ws/bench/2026-12-09_bridge_heartbeat/tools/make_plots.py

The logs are parsed by summarise_logs.py, so the plots and its printed
tables always come from the same numbers.

Style follows ros2_ws/bench/2026-11-18_hardware_launch/tools/make_plots.py:
10 inch wide figures, light grid, legend font 9, 120 dpi. Each loop keeps
one colour in both plots, and in the stall plot also its own marker shape,
so the loops can be told apart without colour.
"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import summarise_logs  # noqa: E402

PLOTS = os.path.join(HERE, '..', 'plots')
DPI = 120

# Colour and marker per loop, in the order of summarise_logs.LOOPS.
STYLE = {
    'loop1_console.txt': ('C0', 'o'),
    'loop2_console.txt': ('C1', 's'),
    'loop4_console.txt': ('C4', 'D'),
    'fix_console.txt': ('C2', '^'),
}
ARM_DELAY = 5.0         # s, nucleo_bridge.yaml arm_delay
WATCHDOG_MS = 300       # firmware CMD_TIMEOUT_MS


def save(fig, name):
    """Write one figure to ../plots and report its size."""
    path = os.path.join(PLOTS, name)
    fig.savefig(path, dpi=DPI)
    plt.close(fig)
    print(f'Saved {os.path.relpath(path)} ({os.path.getsize(path) // 1024} KB)')


def plot_trips(loops):
    """Bar chart: watchdog trips out of the launches in each loop."""
    fig, ax = plt.subplots(figsize=(10, 4.5))
    labels, trips, totals, colours = [], [], [], []
    for name, label, _desc, runs in loops:
        labels.append(label)
        trips.append(sum(r['trips'] for r in runs))
        totals.append(len(runs))
        colours.append(STYLE[name][0])
    x = range(len(labels))
    ax.bar(x, trips, width=0.6, color=colours)
    for i, (n, total) in enumerate(zip(trips, totals)):
        # Labelled above the bar, so the zero bar of the fix still has one.
        ax.text(i, n + 0.15, f'{n} of {total}', ha='center', va='bottom', fontsize=10)
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels)
    ax.set_ylim(0, max(trips) + 1.5)
    ax.set_ylabel('watchdog trips')
    ax.set_title('Watchdog trips per loop of 20 launches, 2026-12-09')
    ax.grid(True, axis='y', alpha=0.3)
    ax.set_axisbelow(True)
    fig.tight_layout()
    save(fig, 'trips_per_loop.png')


def plot_onsets(loops):
    """Scatter: when each stall began, and how long the stuck publish() took."""
    fig, ax = plt.subplots(figsize=(10, 5.5))
    for name, label, _desc, runs in loops:
        colour, marker = STYLE[name]
        tripped = [(s[2], s[1]) for r in runs if r['trips'] for s in r['stalls']]
        missed = [(s[2], s[1]) for r in runs if not r['trips'] for s in r['stalls']]
        # Every run here has at most one stall, so a run that tripped tells
        # which stall caused it.
        if tripped:
            ax.scatter(*zip(*tripped), s=70, marker=marker, color=colour,
                       edgecolor=colour, label=f'{label}: stall, watchdog tripped')
        if missed:
            ax.scatter(*zip(*missed), s=70, marker=marker, facecolor='none',
                       edgecolor=colour, linewidth=1.5,
                       label=f'{label}: stall, no trip')
    ax.axvline(ARM_DELAY, color='black', linewidth=1.0, linestyle='--')
    ax.text(ARM_DELAY - 0.05, 40, 'arm_delay: E,1 sent here after the fix',
            rotation=90, ha='right', va='bottom', fontsize=9)
    ax.axhline(WATCHDOG_MS, color='black', linewidth=1.0, linestyle='--')
    ax.text(0.1, WATCHDOG_MS + 6, 'firmware watchdog (300 ms)', ha='left',
            va='bottom', fontsize=9)
    ax.set_xlim(0, 6)
    ax.set_ylim(0, 400)
    ax.set_xlabel('stall onset (s after the end of the start-up handshake)')
    ax.set_ylabel('duration of the stuck publish() (ms)')
    ax.set_title('Every executor stall began within 3.2 s of the handshake, 2026-12-09')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='lower left', fontsize=9)
    fig.tight_layout()
    save(fig, 'stall_onset.png')


def main():
    """Parse the logs once and draw both plots."""
    os.makedirs(PLOTS, exist_ok=True)
    loops = summarise_logs.load_all()
    plot_trips(loops)
    plot_onsets(loops)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
