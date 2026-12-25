#!/usr/bin/env python3
"""Evaluate recorded runs (part 5): ATE, detection delay, false positives, task success.

    python3 scripts/evaluate.py --bags bags --out analysis/results
    python3 scripts/evaluate.py --bags bags --set adaptive --out analysis/results

No colcon build needed: src/ftl_bringup is put on sys.path here. Parsed bags are
cached in analysis/cache/ (npz); reading an uncached bag needs rosbag2_py, so if
it is missing the script re-runs itself with /opt/ros/jazzy/setup.bash sourced.
"""

import argparse
import csv
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'ftl_bringup'))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from ftl_bringup import bag_reader  # noqa: E402
from ftl_bringup import evaluation as ev  # noqa: E402

ROS_SETUP = '/opt/ros/jazzy/setup.bash'
LABELS = {'odom': '/odom (EKF)', 'wheel': '/wheel/odom', 'amcl': '/amcl_pose'}
COLORS = {'gt': '#191919', 'odom': '#257de0', 'wheel': '#f47230', 'amcl': '#00b894'}


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bags', default='bags', help='bag root folder')
    ap.add_argument('--set', default='', help='evaluate bags/<set>/ (e.g. adaptive)')
    ap.add_argument('--runs-file', default='',
                    help='text file listing run folders (one per line, # comments) to evaluate '
                         'together instead of --set, e.g. a baseline merged from several folders')
    ap.add_argument('--name', default='',
                    help='output subfolder / set label for --runs-file (default: file stem)')
    ap.add_argument('--out', default='analysis/results')
    ap.add_argument('--cache', default='analysis/cache')
    ap.add_argument('--route', default=os.path.join(
        ROOT, 'src', 'ftl_bringup', 'config', 'routes', 'tb3_world_loop.yaml'))
    ap.add_argument('--spawn', type=float, nargs=3, default=(-2.0, -0.5, 0.0),
                    metavar=('X', 'Y', 'YAW'), help='spawn pose in world = map origin')
    ap.add_argument('--grace', type=float, default=5.0,
                    help='s after fault end still counted as a detection')
    ap.add_argument('--post-window', type=float, default=30.0,
                    help='s after a fault used for the post-fault error')
    ap.add_argument('--warmup', type=float, default=5.0,
                    help='s after health monitor start ignored for false positives')
    ap.add_argument('--tol', type=float, default=0.30, help='waypoint reach tolerance (m)')
    ap.add_argument('--max-offset', type=float, default=1.0,
                    help='max |receive - header stamp| (s); larger = foreign sim message')
    ap.add_argument('--contaminated', type=float, default=0.01,
                    help='foreign message fraction above which a run is flagged')
    ap.add_argument('--refresh', action='store_true', help='ignore the bag cache')
    ap.add_argument('--no-plots', action='store_true')
    return ap.parse_args()


def find_runs(root):
    runs = []
    if not os.path.isdir(root):
        return runs
    for name in sorted(os.listdir(root)):
        d = os.path.join(root, name)
        if name.startswith(('_', '.')) or not os.path.isdir(d):
            continue
        if os.path.exists(os.path.join(d, 'metadata.yaml')):
            runs.append(d)
    return runs


def read_runs_file(path, bags_root):
    runs = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if not line:
                continue
            d = line if os.path.isabs(line) else os.path.join(bags_root, line)
            if not os.path.exists(os.path.join(d, 'metadata.yaml')):
                sys.exit(f'{path}: not a bag folder: {d}')
            runs.append(d)
    return runs


def cache_for(run, bags_root, cache_root):
    """Cache folder mirrors the bag folder layout (bags/x -> cache/, bags/s/x -> cache/s/),
    so runs with the same name in different sets never share a cache file."""
    rel = os.path.relpath(os.path.dirname(os.path.abspath(run)), os.path.abspath(bags_root))
    return cache_root if rel == '.' else os.path.join(cache_root, rel)


def ensure_ros(runs, cache):
    """Re-exec under a sourced ROS environment if an uncached bag must be read.
    cache: function run -> cache folder."""
    missing = [r for r in runs if not os.path.exists(
        os.path.join(cache(r), os.path.basename(r) + '.npz'))]
    if not missing or bag_reader.ros_available():
        return
    if os.environ.get('FTL_EVAL_REEXEC') or not os.path.exists(ROS_SETUP):
        sys.exit('rosbag2_py not importable; source /opt/ros/jazzy/setup.bash first')
    os.environ['FTL_EVAL_REEXEC'] = '1'
    cmd = f'source {ROS_SETUP} && exec python3 "$@"'
    os.execvp('bash', ['bash', '-c', cmd, 'bash', os.path.abspath(__file__)] + sys.argv[1:])


def fmt(v):
    if isinstance(v, float):
        return '' if math.isnan(v) else f'{v:.4f}'
    return v


def write_csv(path, rows, fields=None):
    if not rows:
        return
    fields = fields or list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator='\n')
        w.writeheader()
        for r in rows:
            w.writerow({k: fmt(r.get(k, '')) for k in fields})


SCENARIO_METRICS = [
    'odom_ate_rmse', 'wheel_ate_rmse', 'amcl_ate_rmse',
    'odom_max', 'wheel_max', 'amcl_max',
    'odom_yaw_rmse', 'wheel_yaw_rmse', 'amcl_yaw_rmse',
    'odom_fault_ate_rmse', 'wheel_fault_ate_rmse', 'amcl_fault_ate_rmse',
    'odom_post_ate_rmse', 'wheel_post_ate_rmse', 'amcl_post_ate_rmse',
    'odom_ate_rmse_aligned', 'wheel_ate_rmse_aligned', 'amcl_ate_rmse_aligned',
    'detection_delay_mean', 'fp_count', 'fp_per_min', 'fp_system_count', 'route_time_s',
]


def per_scenario(rows, det_rows):
    out = []
    scenarios = list(dict.fromkeys(r['scenario'] for r in rows))
    for subset in ('all', 'clean'):
        for sc in scenarios:
            rs = [r for r in rows if r['scenario'] == sc and (subset == 'all' or not r['contaminated'])]
            if not rs:
                continue
            names = {r['run'] for r in rs}
            ds = [d for d in det_rows if d['run'] in names]
            o = {'scenario': sc, 'subset': subset, 'n_runs': len(rs),
                 'n_contaminated': sum(bool(r['contaminated']) for r in rs),
                 'success_rate': float(np.mean([bool(r['success']) for r in rs])),
                 'n_success': sum(bool(r['success']) for r in rs),
                 'fault_instances': len(ds),
                 'detection_rate': (sum(d['detected'] for d in ds) / len(ds)) if ds else math.nan}
            for m in SCENARIO_METRICS:
                mean, std, n = ev.mean_std([r.get(m, math.nan) for r in rs])
                o[f'{m}_mean'], o[f'{m}_std'], o[f'{m}_n'] = mean, std, n
            mean, std, n = ev.mean_std([d['delay'] for d in ds])
            o['delay_per_fault_mean'], o['delay_per_fault_std'] = mean, std
            out.append(o)
    return out


# ------------------------------------------------------------------ plots
def make_plots(plot_dir, runs_series, rows, scen_rows):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib not installed: skipping plots')
        return False
    os.makedirs(plot_dir, exist_ok=True)
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.grid': True, 'grid.color': '#e6e6e6', 'font.size': 9})

    # one representative run per scenario: first clean run, else first run
    chosen = {}
    for r in rows:
        sc = r['scenario']
        if sc not in chosen or (chosen[sc]['contaminated'] and not r['contaminated']):
            chosen[sc] = r
    for sc, r in chosen.items():
        s = runs_series[r['run']]
        tag = ' [CONTAMINATED: foreign sim messages]' if r['contaminated'] else ''
        # trajectory
        fig, ax = plt.subplots(figsize=(6, 5.5))
        ax.plot(s['gt_map'][:, 0], s['gt_map'][:, 1], color=COLORS['gt'], lw=2,
                label='ground truth')
        for k in ('wheel', 'odom'):
            t, est, _ = s[k]
            ax.plot(est[:, 0], est[:, 1], color=COLORS[k], lw=1.5, label=LABELS[k])
        t, est, _ = s['amcl']
        ax.plot(est[:, 0], est[:, 1], 'o', ms=4, color=COLORS['amcl'],
                mec='white', mew=0.8, label=LABELS['amcl'])
        ax.set_aspect('equal')
        ax.set_xlabel('x map (m)')
        ax.set_ylabel('y map (m)')
        ax.set_title(f'{r["run"]}: trajectory vs ground truth{tag}', fontsize=9)
        ax.legend(frameon=False, fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(plot_dir, f'traj_{sc}.png'), dpi=130)
        plt.close(fig)
        # error over time
        fig, ax = plt.subplots(figsize=(8, 3.5))
        o = s['origin']
        for i, iv in enumerate(s['intervals']):
            end = iv['end'] if math.isfinite(iv['end']) else s['gt_t'][-1]
            ax.axvspan(iv['start'] - o, end - o, color='#d9d9d9', alpha=0.6, lw=0,
                       label='fault window' if i == 0 else None)
            ax.text(iv['start'] - o, 1.0, f' {iv["name"]}', transform=ax.get_xaxis_transform(),
                    va='top', fontsize=7, color='#666666')
        for k in ('wheel', 'odom', 'amcl'):
            t, _, pos = s[k]
            style = dict(color=COLORS[k], label=LABELS[k])
            if k == 'amcl':
                ax.plot(t - o, pos, 'o-', ms=3, lw=1, **style)
            else:
                ax.plot(t - o, pos, lw=1.5, **style)
        ax.set_xlabel('scenario time (s)')
        ax.set_ylabel('position error (m)')
        ax.set_ylim(bottom=0)
        ax.set_title(f'{r["run"]}: position error vs ground truth{tag}', fontsize=9)
        ax.legend(frameon=False, fontsize=8, loc='upper left', bbox_to_anchor=(1.0, 1.0))
        fig.tight_layout()
        fig.savefig(os.path.join(plot_dir, f'error_{sc}.png'), dpi=130)
        plt.close(fig)

    # ATE bar chart per scenario (all runs and clean runs)
    for subset in ('all', 'clean'):
        sr = [x for x in scen_rows if x['subset'] == subset]
        if not sr:
            continue
        fig, ax = plt.subplots(figsize=(max(7, 0.9 * len(sr)), 4))
        x = np.arange(len(sr))
        w = 0.27
        for i, k in enumerate(('odom', 'wheel', 'amcl')):
            m = [v[f'{k}_ate_rmse_mean'] for v in sr]
            e = [v[f'{k}_ate_rmse_std'] for v in sr]
            ax.bar(x + (i - 1) * w, m, w * 0.92, yerr=e, color=COLORS[k], label=LABELS[k],
                   error_kw={'elinewidth': 1, 'ecolor': '#666666', 'capsize': 2})
        ax.set_xticks(x)
        ax.set_xticklabels([f'{v["scenario"]}\n(n={v["n_runs"]})' for v in sr],
                           rotation=30, ha='right', fontsize=8)
        ax.set_ylabel('ATE RMSE (m), mean ± std')
        ax.set_title(f'Position ATE per scenario ({subset} runs, no alignment)', fontsize=9)
        ax.legend(frameon=False, fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(plot_dir, f'ate_per_scenario_{subset}.png'), dpi=130)
        plt.close(fig)
    return True


def main():
    args = parse_args()
    if args.runs_file:
        label = args.name or os.path.splitext(os.path.basename(args.runs_file))[0]
        runs = read_runs_file(args.runs_file, args.bags)
        bags_root = args.runs_file
    else:
        label = args.set
        bags_root = os.path.join(args.bags, args.set) if args.set else args.bags
        runs = find_runs(bags_root)
    out_dir = os.path.join(args.out, label) if label else args.out
    if not runs:
        sys.exit(f'no bags found in {bags_root}')

    def cache_of(r):
        return cache_for(r, args.bags, args.cache)
    if args.refresh:
        for r in runs:
            p = os.path.join(cache_of(r), os.path.basename(r) + '.npz')
            if os.path.exists(p):
                os.remove(p)
    ensure_ros(runs, cache_of)
    os.makedirs(out_dir, exist_ok=True)

    with open(args.route, encoding='utf-8') as f:
        waypoints, laps = ev.route_from_yaml(yaml.safe_load(f)['route'], tuple(args.spawn))

    rows, det_rows, series = [], [], {}
    for i, run_dir in enumerate(runs):
        name = os.path.basename(run_dir)
        print(f'[{i + 1}/{len(runs)}] {name}', flush=True)
        data = bag_reader.load_run(run_dir, cache_of(run_dir))
        active = bag_reader.json_list(data, 'active_faults')
        summary = None
        sp = os.path.join(run_dir, 'run_summary.json')
        if os.path.exists(sp):
            with open(sp, encoding='utf-8') as f:
                summary = json.load(f)
        row, det, s = ev.evaluate_run(
            data, tuple(args.spawn), waypoints, laps, summary,
            grace=args.grace, post_window=args.post_window, warmup=args.warmup,
            tol=args.tol, max_offset=args.max_offset,
            active_msgs=active,
            health_msgs=bag_reader.json_list(data, 'sensor_health'),
            event_msgs=bag_reader.json_list(data, 'events'))
        scenario = next((m['scenario'] for m in active if m.get('scenario')), None) \
            or ev.scenario_from_name(name)
        row = {'run': name, 'scenario': scenario, 'set': label or 'baseline',
               'contaminated': bool(row['foreign_msg_frac'] > args.contaminated), **row}
        rows.append(row)
        for d in det:
            det_rows.append({'run': name, 'scenario': scenario,
                             'contaminated': row['contaminated'], **d})
        series[name] = s

    scen_rows = per_scenario(rows, det_rows)
    write_csv(os.path.join(out_dir, 'per_run.csv'), rows)
    write_csv(os.path.join(out_dir, 'per_scenario.csv'), scen_rows)
    write_csv(os.path.join(out_dir, 'detection.csv'), det_rows, fields=[
        'run', 'scenario', 'contaminated', 'fault', 'sensor', 'type', 't_start', 't_end',
        'detected', 'detected_in_fault', 'delay', 'check', 'delay_event', 'delay_any',
        'any_sensor'])
    if not args.no_plots:
        make_plots(os.path.join(out_dir, 'plots'), series, rows, scen_rows)

    print(f'\n{"scenario":18s} {"n":>2s} {"bad":>3s} {"odom":>6s} {"wheel":>6s} {"amcl":>6s} '
          f'{"det":>5s} {"delay":>6s} {"FP/min":>6s} {"succ":>4s}')
    for o in scen_rows:
        if o['subset'] != 'all':
            continue
        print(f'{o["scenario"]:18s} {o["n_runs"]:2d} {o["n_contaminated"]:3d} '
              f'{o["odom_ate_rmse_mean"]:6.3f} {o["wheel_ate_rmse_mean"]:6.3f} '
              f'{o["amcl_ate_rmse_mean"]:6.3f} {o["detection_rate"]:5.2f} '
              f'{o["delay_per_fault_mean"]:6.2f} {o["fp_per_min_mean"]:6.2f} '
              f'{o["n_success"]}/{o["n_runs"]}')
    print(f'\nwrote {out_dir}/per_run.csv, per_scenario.csv, detection.csv')


if __name__ == '__main__':
    main()
