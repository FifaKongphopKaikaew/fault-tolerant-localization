#!/usr/bin/env python3
"""Compare fusion configurations from evaluate.py outputs.

    python3 analysis/compare_sets.py                       # baseline adaptive rejection
    python3 analysis/compare_sets.py --sets baseline adaptive --subset clean

Reads analysis/results/<set>/per_scenario.csv and writes analysis/comparison/:
comparison.csv (long format), comparison.md (tables), and bar charts.
"""

import argparse
import csv
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# (column prefix in per_scenario.csv, label, lower is better)
METRICS = [
    ('success_gt_rate', 'route success (ground truth) rate', False),
    ('success_rate', 'route success reported by Nav2', False),
    ('odom_ate_rmse', 'ATE /odom (EKF) [m]', True),
    ('amcl_ate_rmse', 'ATE /amcl_pose [m]', True),
    ('wheel_ate_rmse', 'ATE /wheel/odom [m]', True),
    ('odom_fault_ate_rmse', 'ATE /odom during fault [m]', True),
    ('odom_post_ate_rmse', 'ATE /odom after fault [m]', True),
    ('detection_delay_mean', 'detection delay [s]', True),
    ('fp_per_min', 'false positives [1/min]', True),
    ('route_time_s', 'route time [s]', True),
]
SCENARIO_ORDER = ['nominal', 'imu_freeze', 'imu_gyro_bias', 'imu_gyro_drift', 'imu_spikes',
                  'imu_stamp_offset', 'odom_delay', 'odom_dropout', 'wheel_slip',
                  'scan_dropout', 'combined']


def fnum(v):
    try:
        x = float(v)
        return None if math.isnan(x) else x
    except (TypeError, ValueError):
        return None


def read_csv(path):
    with open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))


def load(results, s, subset):
    path = os.path.join(results, s, 'per_scenario.csv')
    if not os.path.exists(path):
        raise SystemExit(f'missing {path} - run scripts/evaluate.py for set "{s}" first')
    out = {}
    for row in read_csv(path):
        if row.get('subset', 'all') == subset:
            out[row['scenario']] = row
    # Route success judged from ground truth (all waypoints within tolerance, in order).
    # run_summary.json only says Nav2 *believed* it reached the waypoints, which is not
    # true when localization has drifted, and the hand-recorded runs have no summary.
    runs = read_csv(os.path.join(results, s, 'per_run.csv'))
    for sc, row in out.items():
        rs = [r for r in runs if r['scenario'] == sc
              and (subset != 'clean' or r.get('contaminated') != 'True')]
        if rs:
            row['success_gt_rate'] = sum(r['success_gt'] == 'True' for r in rs) / len(rs)
    return out


def override_baseline_detection(data, results, tuning, sets):
    """Hand-recorded baseline runs were recorded with the OLD health thresholds; the
    adaptive/rejection sets (and baseline_rerun) with the tuned ones. For a fair
    comparison, take those runs' detection delay from the offline replay with the tuned
    thresholds (analysis/tuning/compare_detection.csv, params=after) and keep the live
    values for runs recorded after tuning."""
    if 'baseline' not in sets:
        return False
    replay_path = os.path.join(tuning, 'compare_detection.csv')
    if not os.path.exists(replay_path):
        return False
    replay = {(r['run'], r['fault']): r for r in read_csv(replay_path)
              if r['params'] == 'after'}
    live = read_csv(os.path.join(results, 'baseline', 'detection.csv'))
    per_sc = {}
    for r in live:
        src = replay.get((r['run'], r['fault']), r)
        d = fnum(src['delay']) if src['detected'] == 'True' else None
        per_sc.setdefault(r['scenario'], []).append(d)
    for sc, ds in per_sc.items():
        row = data['baseline'].get(sc)
        got = [d for d in ds if d is not None]
        if row is None or not got:
            continue
        m = sum(got) / len(got)
        sd = (sum((d - m) ** 2 for d in got) / (len(got) - 1)) ** 0.5 if len(got) > 1 else 0.0
        row['detection_delay_mean_mean'] = m
        row['detection_delay_mean_std'] = sd
        row['detection_delay_mean_n'] = len(got)
    return True


def value(row, key):
    """(mean, std, n) for a metric; success_rate has no _mean column."""
    if row is None:
        return None, None, 0
    if key + '_mean' in row:
        return fnum(row[key + '_mean']), fnum(row.get(key + '_std')), int(
            fnum(row.get(key + '_n')) or 0)
    return fnum(row.get(key)), None, int(fnum(row.get('n_runs')) or 0)


def fmt(m, s, key):
    if m is None:
        return '–'
    if key.startswith('success'):
        return f'{100 * m:.0f}%'
    return f'{m:.3f}' if s is None else f'{m:.3f} ± {s:.3f}'


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--results', default=os.path.join(HERE, 'results'))
    ap.add_argument('--sets', nargs='+', default=['baseline', 'adaptive', 'rejection'])
    ap.add_argument('--subset', default='all', help='all | clean (see per_scenario.csv)')
    ap.add_argument('--out', default=os.path.join(HERE, 'comparison'))
    ap.add_argument('--tuning', default=os.path.join(HERE, 'tuning'))
    args = ap.parse_args()
    data = {s: load(args.results, s, args.subset) for s in args.sets}
    replayed = override_baseline_detection(data, args.results, args.tuning, args.sets)
    scen = [s for s in SCENARIO_ORDER if any(s in d for d in data.values())]
    scen += sorted({k for d in data.values() for k in d} - set(scen))
    os.makedirs(args.out, exist_ok=True)

    rows = []
    for sc in scen:
        for s in args.sets:
            r = data[s].get(sc)
            for key, _, _ in METRICS:
                m, sd, n = value(r, key)
                rows.append({'scenario': sc, 'set': s, 'metric': key, 'mean': m,
                             'std': sd, 'n': n, 'n_runs': r['n_runs'] if r else 0})
    with open(os.path.join(args.out, 'comparison.csv'), 'w', newline='',
              encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    lines = [f'# Fusion comparison ({", ".join(args.sets)}; subset={args.subset})', '',
             'mean ± std over runs; best value per scenario in **bold**.', '']
    if replayed:
        lines += ['Baseline detection delay: hand-recorded runs re-evaluated by offline replay '
                  'with the tuned health thresholds (same thresholds as the other sets).', '']
    for key, label, lower in METRICS:
        lines += [f'## {label}', '', '| scenario | ' + ' | '.join(args.sets) + ' |',
                  '|---|' + '---|' * len(args.sets)]
        for sc in scen:
            vals = [value(data[s].get(sc), key) for s in args.sets]
            ms = [v[0] for v in vals if v[0] is not None]
            best = (min(ms) if lower else max(ms)) if len(ms) > 1 else None
            cells = []
            for m, sd, _ in vals:
                c = fmt(m, sd, key)
                cells.append(f'**{c}**' if best is not None and m == best else c)
            lines.append(f'| {sc} | ' + ' | '.join(cells) + ' |')
        lines.append('')
    with open(os.path.join(args.out, 'comparison.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines))

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib not available - skipped plots')
        return
    colors = ['#7f7f7f', '#2a9d8f', '#e76f51', '#457b9d']
    for key, label, _ in METRICS:
        fig, ax = plt.subplots(figsize=(11, 4))
        width = 0.8 / len(args.sets)
        for i, s in enumerate(args.sets):
            vals = [value(data[s].get(sc), key) for sc in scen]
            xs = [j + (i - (len(args.sets) - 1) / 2) * width for j in range(len(scen))]
            ax.bar(xs, [v[0] or 0 for v in vals], width, yerr=[v[1] or 0 for v in vals],
                   label=s, color=colors[i % len(colors)], capsize=2)
        ax.set_xticks(range(len(scen)))
        ax.set_xticklabels(scen, rotation=30, ha='right')
        ax.set_ylabel(label)
        ax.set_title(label)
        ax.legend(frameon=False)
        ax.grid(axis='y', alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(args.out, f'{key}.png'), dpi=130)
        plt.close(fig)
    print(f'wrote {args.out}/comparison.csv, comparison.md and {len(METRICS)} plots')


if __name__ == '__main__':
    main()
