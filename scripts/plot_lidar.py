#!/usr/bin/env python3
"""Plot the LiDAR side of a run: AMCL accuracy and what the system did about the LiDAR.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/plot_lidar.py demo_runs/bags/demo_long_sequence_a1 \
        --scenario demo_runs/heldout/heldout_long_sequence.yaml --out lidar.png

The EKF does not use the LiDAR, so its effect shows up in AMCL and in the
map->odom keeper, not in the EKF covariance (see scripts/plot_covariance.py).

Panel 1: AMCL position error vs ground truth, with AMCL's own 2 sigma
         (from the /amcl_pose covariance), and the /initialpose re-inits.
Panel 2: timelines: LiDAR health level, keeper holding map->odom, system state.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'src', 'ftl_bringup'))
from ftl_bringup.frames import world_to_map  # noqa: E402

TOPICS = ['/clock', '/amcl_pose', '/ground_truth/odom', '/initialpose',
          '/health_monitor/sensor_health', '/adaptive_fusion/map_odom',
          '/adaptive_fusion/state']
LEVEL_COLOR = {'OK': '#4daf4a', 'STALE': '#bbbbbb', 'WARN': '#f0b400', 'ERROR': '#e41a1c'}
STATE_COLOR = {'NORMAL': '#4daf4a', 'RECOVERING': '#a6d96a', 'DEGRADED': '#fd8d3c',
               'CRITICAL': '#e41a1c'}


def read_bag(bag_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = [t for t in TOPICS if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    cls = {t: get_message(types[t]) for t in present}
    out = {t: [] for t in TOPICS}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, cls[topic])
        if topic == '/clock':
            out[topic].append(msg.clock.sec + msg.clock.nanosec * 1e-9)
        elif topic in ('/amcl_pose', '/initialpose'):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p, c = msg.pose.pose, msg.pose.covariance
            out[topic].append((t, p.position.x, p.position.y, c[0], c[7]))
        elif topic == '/ground_truth/odom':
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose
            out[topic].append((t, p.position.x, p.position.y,
                               2.0 * math.atan2(p.orientation.z, p.orientation.w)))
        else:  # JSON status strings, each with a sim-time 'stamp'
            try:
                out[topic].append(json.loads(msg.data))
            except ValueError:
                pass
    return out


def segments(times, values):
    """[(start, end, value)] runs of equal consecutive values."""
    segs = []
    for i, (t, v) in enumerate(zip(times, values)):
        if segs and segs[-1][2] == v:
            continue
        if segs:
            segs[-1][1] = t
        segs.append([t, None, v])
    if segs:
        segs[-1][1] = times[-1]
    return segs


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--scenario', help='scenario YAML (fault windows to shade)')
    ap.add_argument('--spawn', type=float, nargs=3, default=(-2.0, -0.5, 0.0))
    ap.add_argument('--out', default='lidar.png')
    args = ap.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import yaml

    d = read_bag(args.bag)
    t0 = d['/clock'][0] if d['/clock'] else 0.0
    faults = yaml.safe_load(open(args.scenario))['scenario']['faults'] if args.scenario else []

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True,
                                   gridspec_kw={'height_ratios': [2.2, 1]})
    for f in faults:
        col = '#f4cccc' if f['sensor'] == 'scan' else '#e6e6e6'
        for ax in (ax1, ax2):
            ax.axvspan(f['start'], f['start'] + f['duration'], color=col, alpha=0.6, lw=0)
        ax1.text(f['start'], 1.01, f['name'], transform=ax1.get_xaxis_transform(),
                 fontsize=7, color='#555555', va='bottom')

    # Panel 1: AMCL error vs its own 2 sigma
    a = np.array(d['/amcl_pose'])
    g = np.array(d['/ground_truth/odom'])
    gm = np.array([world_to_map(x, y, yaw, *args.spawn)[:2] for _, x, y, yaw in g])
    gx = np.interp(a[:, 0], g[:, 0], gm[:, 0])
    gy = np.interp(a[:, 0], g[:, 0], gm[:, 1])
    err = np.hypot(a[:, 1] - gx, a[:, 2] - gy)
    sig2 = 2.0 * np.sqrt(a[:, 3] + a[:, 4])
    ta = a[:, 0] - t0
    # AMCL publishes only when it updates (robot moving, scans arriving), so short
    # pauses are normal; break the lines and label only silences longer than 8 s.
    cut = np.where(np.diff(ta) > 8.0)[0] + 1
    tg, sg, eg = (np.insert(v, cut, np.nan) for v in (ta, sig2, err))
    ax1.plot(tg, sg, color='#2166ac', ls='--', lw=1.3, label='AMCL 2 sigma (own covariance)')
    ax1.plot(tg, eg, 'o-', ms=2.5, lw=1, color='#1b9e77', label='AMCL real error vs ground truth')
    for i in cut:
        if ta[i - 1] < 13.0:      # start-up: robot not moving yet, AMCL quiet anyway
            continue
        ax1.annotate(f'no AMCL output\n({ta[i] - ta[i - 1]:.0f} s)',
                     xy=((ta[i - 1] + ta[i]) / 2, 0.5), xycoords=('data', 'axes fraction'),
                     ha='center', fontsize=8, color='#555555')
    # the first /initialpose is the start-up initial pose (ftl_initial_pose), not the keeper
    reinit = [r[0] - t0 for r in d['/initialpose']]
    if reinit:
        ax1.axvline(reinit[0], color='#999999', lw=1.0, ls=':', label='start-up initial pose')
    for i, tr in enumerate(reinit[1:]):
        ax1.axvline(tr, color='#7b3294', lw=1.2, ls=':',
                    label='keeper re-inits AMCL (/initialpose)' if i == 0 else None)
    ax1.set_ylabel('position [m]')
    ax1.set_ylim(0, max(float(np.nanmax(err)), float(np.nanmax(sig2))) * 1.15)
    ax1.set_title('AMCL (uses the LiDAR): real error vs its own 2 sigma', fontsize=10, loc='left')
    ax1.legend(fontsize=8, loc='upper right')
    outside = err > sig2
    if outside.any():
        ax1.plot(ta[outside], err[outside], 'x', color='#d7191c', ms=6,
                 label='error above 2 sigma')
        ax1.legend(fontsize=8, loc='upper right')

    # Panel 2: timelines
    rows = []
    h = d['/health_monitor/sensor_health']
    if h:
        rows.append(('LiDAR health', segments([m['stamp'] - t0 for m in h],
                     [m['sensors'].get('scan', {}).get('level', 'OK') for m in h]), LEVEL_COLOR))
    k = d['/adaptive_fusion/map_odom']
    if k:
        rows.append(('keeper holds map->odom', segments(
            [m['stamp'] - t0 for m in k],
            ['ERROR' if m.get('holding') else 'OK' for m in k]),
            {'ERROR': '#7b3294', 'OK': '#f2f2f2'}))
    s = d['/adaptive_fusion/state']
    if s:
        rows.append(('system state', segments([m['stamp'] - t0 for m in s],
                     [m['state'] for m in s]), STATE_COLOR))
    for y, (label, segs, colors) in enumerate(reversed(rows)):
        for start, end, v in segs:
            ax2.broken_barh([(start, end - start)], (y - 0.35, 0.7),
                            color=colors.get(v, '#999999'), lw=0)
    ax2.set_yticks(range(len(rows)))
    ax2.set_yticklabels([r[0] for r in reversed(rows)], fontsize=8)
    ax2.set_xlabel('sim time [s]')
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in
               ('#4daf4a', '#f0b400', '#e41a1c', '#7b3294', '#fd8d3c', '#a6d96a')]
    ax2.legend(handles, ['OK / NORMAL', 'WARN', 'ERROR / CRITICAL', 'keeper holding',
                         'DEGRADED', 'RECOVERING'], fontsize=7, ncol=6, loc='upper center',
               bbox_to_anchor=(0.5, -0.35), frameon=False)
    ax2.set_title('LiDAR health, keeper hold and system state (red shading = LiDAR fault)',
                  fontsize=10, loc='left')

    fig.tight_layout()
    fig.savefig(args.out, dpi=130)
    print(f'wrote {args.out}')
    print(f'AMCL: max error {np.nanmax(err):.3f} m; error above own 2 sigma in '
          f'{100.0 * float(np.mean(outside)):.1f} % of poses; keeper re-inits: '
          f'{max(len(d["/initialpose"]) - 1, 0)} (+1 start-up initial pose)')


if __name__ == '__main__':
    main()
