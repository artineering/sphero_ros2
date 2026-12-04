#!/usr/bin/env python3
"""XY trajectory plots from a localization rosbag.

    scripts/plot_localization.py <bag_dir> [out_dir]

Writes traj_overview.png (all robots in the arena) and traj_per_robot.png
(small multiples, one panel per robot on a COMMON span so drift is comparable
between them). Also drops one CSV per robot next to them.
"""
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')                       # headless: the Pi has no display
import matplotlib.pyplot as plt
import rosbag2_py
from geometry_msgs.msg import PoseStamped
from rclpy.serialization import deserialize_message

ARENA_LONG_CM, ARENA_SHORT_CM = 243.84, 182.88

# Categorical slots in fixed order -- never cycled, and the colour follows the
# robot, so adding or dropping one never repaints the others.
SERIES = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300']
INK, INK_MUTED, GRID, SURFACE = '#1a1a19', '#6b6b68', '#e3e3e0', '#fcfcfb'


def read_bag(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out = {}
    while r.has_next():
        topic, data, _t = r.read_next()
        if types.get(topic) != 'geometry_msgs/msg/PoseStamped':
            continue
        m = deserialize_message(data, PoseStamped)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        out.setdefault(topic.split('/')[2], []).append(
            (t, m.pose.position.x, m.pose.position.y))
    for pts in out.values():
        pts.sort()
    return out


def overview(runs, path):
    fig, ax = plt.subplots(figsize=(10, 7.6), facecolor=SURFACE)
    ax.set_facecolor(SURFACE)
    ax.add_patch(plt.Rectangle((0, 0), ARENA_LONG_CM, ARENA_SHORT_CM,
                               fill=False, ec=GRID, lw=2, zorder=1))
    for i, (name, pts) in enumerate(sorted(runs.items())):
        c = SERIES[i % len(SERIES)]
        xs = [p[1] for p in pts]
        ys = [p[2] for p in pts]
        ax.plot(xs, ys, color=c, lw=2, zorder=3)
        # 2px surface ring so overlapping robots stay separable
        ax.plot(xs[0], ys[0], 'o', ms=9, color=c, mec=SURFACE, mew=2, zorder=4)
        # direct label: identity is never colour-alone
        ax.annotate(name.replace('_', '-'), (xs[-1], ys[-1]),
                    textcoords='offset points', xytext=(11, 4),
                    color=INK, fontsize=9.5, zorder=5)
    ax.set_xlim(-14, ARENA_LONG_CM + 34)
    ax.set_ylim(-14, ARENA_SHORT_CM + 14)
    ax.set_aspect('equal')
    ax.set_xlabel('field x  (cm)', color=INK_MUTED, fontsize=10)
    ax.set_ylabel('field y  (cm)', color=INK_MUTED, fontsize=10)
    ax.set_title('Tracked positions in the arena', color=INK, fontsize=13,
                 loc='left', pad=12)
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ax.spines.values():
        s.set_color(GRID)
    ax.tick_params(colors=INK_MUTED, labelsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=150, facecolor=SURFACE)
    plt.close(fig)


def per_robot(runs, path):
    items = sorted(runs.items())
    # One span for every panel: a per-panel autoscale would make 0.3 cm of noise
    # look identical to 14 cm of travel.
    span = max(max(max(p[1] for p in pts) - min(p[1] for p in pts),
                   max(p[2] for p in pts) - min(p[2] for p in pts))
               for _n, pts in items)
    span = max(span * 1.35, 2.0)
    ncol = 3
    nrow = (len(items) + ncol - 1) // ncol
    fig, axes = plt.subplots(nrow, ncol, figsize=(12, 4.2 * nrow),
                             facecolor=SURFACE)
    for i, (name, pts) in enumerate(items):
        ax = axes.flat[i]
        c = SERIES[i % len(SERIES)]
        xs = [p[1] for p in pts]
        ys = [p[2] for p in pts]
        cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
        ax.set_facecolor(SURFACE)
        ax.plot(xs, ys, color=c, lw=2, zorder=3)
        ax.plot(xs[0], ys[0], 'o', ms=9, color=c, mec=SURFACE, mew=2, zorder=4)
        ax.plot(xs[-1], ys[-1], 's', ms=8, color=SURFACE, mec=c, mew=2, zorder=4)
        ax.set_xlim(cx - span / 2, cx + span / 2)
        ax.set_ylim(cy - span / 2, cy + span / 2)
        ax.set_aspect('equal')
        dx, dy = max(xs) - min(xs), max(ys) - min(ys)
        ax.set_title(f'{name.replace("_", "-")}   '
                     f'{dx:.1f} x {dy:.1f} cm', color=INK, fontsize=11,
                     loc='left', pad=8)
        ax.grid(True, color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for s in ax.spines.values():
            s.set_color(GRID)
        ax.tick_params(colors=INK_MUTED, labelsize=8)
        if i // ncol == nrow - 1:
            ax.set_xlabel('x (cm)', color=INK_MUTED, fontsize=9)
        if i % ncol == 0:
            ax.set_ylabel('y (cm)', color=INK_MUTED, fontsize=9)
    for j in range(len(items), nrow * ncol):
        axes.flat[j].axis('off')
    fig.suptitle(f'Per-robot XY, common {span:.0f} cm span   '
                 '(circle = start, square = end)',
                 color=INK, fontsize=13, x=0.012, ha='left')
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    fig.savefig(path, dpi=150, facecolor=SURFACE)
    plt.close(fig)


def main():
    bag = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else '.'
    os.makedirs(out, exist_ok=True)
    runs = read_bag(bag)
    if not runs:
        print('no PoseStamped topics in bag')
        return 1
    for name, pts in sorted(runs.items()):
        with open(os.path.join(out, f'{name}.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'x_cm', 'y_cm'])
            w.writerows(pts)
    overview(runs, os.path.join(out, 'traj_overview.png'))
    per_robot(runs, os.path.join(out, 'traj_per_robot.png'))
    print(f'{len(runs)} robots -> {out}/traj_overview.png, traj_per_robot.png')
    return 0


if __name__ == '__main__':
    sys.exit(main())
