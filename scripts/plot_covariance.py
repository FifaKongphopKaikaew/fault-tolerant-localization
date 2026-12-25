#!/usr/bin/env python3
"""Plot what the fusion gate does to the covariance, and the EKF's own uncertainty.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/plot_covariance.py demo_runs/bags/demo_long_sequence_a1 \
        --scenario demo_runs/heldout/heldout_long_sequence.yaml --out cov.png

Panels (sim time, fault windows shaded):
1. gyro z variance: IMU before the gate (/imu/data) vs what the EKF gets
   (/adaptive_fusion/imu/data)
2. wheel vx and vyaw variance: before the gate (/wheel/odom) vs after
   (/adaptive_fusion/wheel/odom)
3. EKF output (/odom) velocity std (vx, vyaw) from its twist covariance
4. EKF position error vs ground truth, with 2 sigma from the /odom pose covariance

Ground truth is converted world -> odom with the spawn pose (odom frame starts
at the spawn pose, see src/ftl_bringup/ftl_bringup/frames.py).
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'src', 'ftl_bringup'))
from ftl_bringup.frames import world_to_map  # noqa: E402

TOPICS = ['/clock', '/imu/data', '/adaptive_fusion/imu/data', '/wheel/odom',
          '/adaptive_fusion/wheel/odom', '/odom', '/ground_truth/odom']


def read_bag(bag_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    cls = {t: get_message(types[t]) for t in TOPICS if t in types}
    out = {t: [] for t in TOPICS}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, cls[topic])
        if topic == '/clock':
            out[topic].append(msg.clock.sec + msg.clock.nanosec * 1e-9)
            continue
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic.endswith('imu/data'):
            out[topic].append((t, msg.angular_velocity_covariance[8]))
        elif topic == '/ground_truth/odom':
            p = msg.pose.pose
            yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
            out[topic].append((t, p.position.x, p.position.y, yaw))
        elif topic == '/odom':
            p, c, tc = msg.pose.pose, msg.pose.covariance, msg.twist.covariance
            out[topic].append((t, p.position.x, p.position.y, c[0], c[7], tc[0], tc[35]))
        else:  # wheel odometry before / after the gate
            c = msg.twist.covariance
            out[topic].append((t, c[0], c[35]))
    return {k: np.array(v) for k, v in out.items()}


def with_gaps(t, *ys, max_dt=0.3):
    """Insert NaN where messages stop for > max_dt s, so lines do not bridge gaps."""
    t = np.asarray(t, dtype=float)
    cut = np.where(np.diff(t) > max_dt)[0] + 1
    out = [np.insert(t, cut, np.nan)]
    out += [np.insert(np.asarray(y, dtype=float), cut, np.nan) for y in ys]
    return out


def gaps(t, max_dt=0.5):
    """(start, end) of silences longer than max_dt s."""
    t = np.asarray(t, dtype=float)
    idx = np.where(np.diff(t) > max_dt)[0]
    return [(t[i], t[i + 1]) for i in idx]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--scenario', help='scenario YAML (fault windows to shade)')
    ap.add_argument('--spawn', type=float, nargs=3, default=(-2.0, -0.5, 0.0))
    ap.add_argument('--out', default='covariance.png')
    args = ap.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import yaml

    d = read_bag(args.bag)
    t0 = d['/clock'][0] if len(d['/clock']) else d['/odom'][0, 0]

    faults = []
    if args.scenario:
        faults = yaml.safe_load(open(args.scenario))['scenario']['faults']

    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)

    def shade(ax):
        for f in faults:
            ax.axvspan(f['start'], f['start'] + f['duration'], color='#d9d9d9', alpha=0.5, lw=0)

    ax = axes[0]
    shade(ax)
    for topic, lab, col in (('/imu/data', 'before gate (/imu/data)', '#bbbbbb'),
                            ('/adaptive_fusion/imu/data', 'to EKF (/adaptive_fusion/imu/data)',
                             '#d6604d')):
        a = d[topic]
        if len(a):
            tt, yy = with_gaps(a[:, 0] - t0, a[:, 1])
            ax.semilogy(tt, yy, lw=1.5, color=col, label=lab)
    for i, (s, e) in enumerate(gaps(d['/adaptive_fusion/imu/data'][:, 0] - t0)):
        ax.axvspan(s, e, color='#d6604d', alpha=0.25, lw=0,
                   label='ERROR: IMU not sent to EKF' if i == 0 else None)
    ax.set_ylabel('gyro z variance')
    ax.set_title('1. IMU gyro variance: before vs after fusion_gate', fontsize=10, loc='left')
    ax.legend(fontsize=8, loc='upper right')

    ax = axes[1]
    shade(ax)
    a, b = d['/wheel/odom'], d['/adaptive_fusion/wheel/odom']
    if len(a):
        tt, yy = with_gaps(a[:, 0] - t0, a[:, 1])
        ax.semilogy(tt, yy, lw=1.5, color='#bbbbbb', label='vx before gate')
    if len(b):
        tt, vx, vyaw = with_gaps(b[:, 0] - t0, b[:, 1], b[:, 2])
        ax.semilogy(tt, vx, lw=1.5, color='#2166ac', label='vx to EKF')
        ax.semilogy(tt, vyaw, lw=1.2, color='#f4a582', label='vyaw to EKF')
    ax.set_ylabel('wheel variance')
    ax.set_title('2. Wheel odometry variance: before vs after fusion_gate', fontsize=10,
                 loc='left')
    ax.legend(fontsize=8, loc='upper right', ncol=3)

    o = d['/odom']
    ax = axes[2]
    shade(ax)
    ax.semilogy(o[:, 0] - t0, np.sqrt(o[:, 5]), lw=1.5, color='#2166ac', label='vx std [m/s]')
    ax.semilogy(o[:, 0] - t0, np.sqrt(o[:, 6]), lw=1.5, color='#d6604d', label='vyaw std [rad/s]')
    ax.set_ylabel('EKF velocity std')
    ax.set_title('3. EKF output (/odom) velocity uncertainty', fontsize=10, loc='left')
    ax.legend(fontsize=8, loc='upper right')

    ax = axes[3]
    shade(ax)
    g = d['/ground_truth/odom']
    gm = np.array([world_to_map(x, y, yaw, *args.spawn)[:2] for _, x, y, yaw in g])
    gx = np.interp(o[:, 0], g[:, 0], gm[:, 0])
    gy = np.interp(o[:, 0], g[:, 0], gm[:, 1])
    err = np.hypot(o[:, 1] - gx, o[:, 2] - gy)
    sigma2 = 2.0 * np.sqrt(o[:, 3] + o[:, 4])
    ax.plot(o[:, 0] - t0, err, lw=1.5, color='#222222', label='real error vs ground truth')
    ax.set_ylabel('position error [m]')
    ax.set_xlabel('sim time [s]')
    ax.set_title('4. EKF (/odom) position error vs ground truth', fontsize=10, loc='left')
    ax.legend(fontsize=8, loc='upper left')
    ax.set_ylim(0, max(float(np.nanmax(err)) * 1.4, 0.3))
    # The odom-frame EKF fuses velocities only, so its pose covariance grows
    # without bound and is not a useful bound on the error.
    ax.text(0.99, 0.95, f'EKF pose 2 sigma grows without bound (velocity-only fusion): '
            f'{sigma2[len(sigma2) // 2]:.1f} m mid-run, {sigma2[-1]:.1f} m at the end',
            transform=ax.transAxes, ha='right', va='top', fontsize=8, color='#555555')

    for f in faults:
        axes[0].text(f['start'], 1.02, f['name'], transform=axes[0].get_xaxis_transform(),
                     fontsize=7, color='#555555', va='bottom')
    fig.tight_layout()
    fig.savefig(args.out, dpi=130)
    print(f'wrote {args.out}')
    inside = float(np.mean(err <= sigma2)) * 100.0
    print(f'EKF error within 2 sigma: {inside:.1f} % of samples; '
          f'max error {np.nanmax(err):.3f} m; 2 sigma at end {sigma2[-1]:.3f} m')


if __name__ == '__main__':
    main()
