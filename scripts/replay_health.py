#!/usr/bin/env python3
"""Offline replay of the health monitor over recorded bags (threshold tuning).

Feeds the recorded health-monitor INPUT topics (/wheel/odom, /imu/data, /scan,
/odom, /cmd_vel) in receive-time order through ftl_health_monitor.monitor_core
(the ROS-free replica of the node, built on checks.py) and evaluates detection
delay / missed detections / false positives with the same rules as
scripts/evaluate.py (ftl_bringup.evaluation).

    python3 scripts/replay_health.py validate              # replay vs recorded sensor_health
    python3 scripts/replay_health.py margins  [--params Y]  # nominal statistics vs thresholds
    python3 scripts/replay_health.py sweep                 # threshold grid -> sweep.csv
    python3 scripts/replay_health.py compare --before A.yaml --after B.yaml

No colcon build needed. Input topics are cached in analysis/tuning/cache/
(<run>_inputs.npz); building a missing cache entry needs rosbag2_py, so the
script re-runs itself with /opt/ros/jazzy/setup.bash sourced if necessary.
Outputs go to analysis/tuning/.
"""

import argparse
import csv
import itertools
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'ftl_bringup'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'ftl_health_monitor'))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from ftl_bringup import bag_reader  # noqa: E402
from ftl_bringup import evaluation as ev  # noqa: E402
from ftl_health_monitor import monitor_core as mc  # noqa: E402

ROS_SETUP = '/opt/ros/jazzy/setup.bash'
CONFIG = os.path.join(ROOT, 'src', 'ftl_bringup', 'config', 'health_monitor.yaml')
OUT = os.path.join(ROOT, 'analysis', 'tuning')
# Runs that must not be used (analysis/qa/data_quality.md): batch runs recorded
# with leftover Gazebo servers, and imu_freeze_012116 (route started after the fault).
EXCLUDE = {'scan_dropout_run02', 'scan_dropout_run03', 'scan_dropout_run04',
           'scan_dropout_run05', 'combined_run01', 'combined_run02', 'combined_run03',
           'combined_run04', 'combined_run05', 'imu_freeze_20261207_012116'}
SENSORS = ('odom', 'imu', 'scan', 'fused', 'system')


# ------------------------------------------------------------------ helpers
def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('validate', 'margins', 'sweep', 'compare'))
    ap.add_argument('--bags', default=os.path.join(ROOT, 'bags'))
    ap.add_argument('--cache', default=os.path.join(ROOT, 'analysis', 'cache'),
                    help='cache of scripts/evaluate.py (labels, recorded health)')
    ap.add_argument('--input-cache', default=os.path.join(OUT, 'cache'))
    ap.add_argument('--out', default=OUT)
    ap.add_argument('--params', default=CONFIG, help='health_monitor.yaml to replay')
    ap.add_argument('--before', default=None, help='compare: baseline yaml')
    ap.add_argument('--after', default=CONFIG, help='compare: tuned yaml')
    ap.add_argument('--all-runs', action='store_true',
                    help='include the excluded (contaminated / unusable) runs')
    ap.add_argument('--no-stall-repair', action='store_true',
                    help='use raw bag receive times even where the recorder stalled')
    ap.add_argument('--grace', type=float, default=5.0)
    ap.add_argument('--warmup', type=float, default=5.0)
    ap.add_argument('--max-offset', type=float, default=1.0)
    ap.add_argument('--jobs', type=int, default=min(8, os.cpu_count() or 1))
    return ap.parse_args()


def load_params(path):
    with open(path) as f:
        return mc.params_from_yaml_dict(yaml.safe_load(f))


def find_runs(bags, all_runs=False):
    out = []
    for name in sorted(os.listdir(bags)):
        d = os.path.join(bags, name)
        if name.startswith(('_', '.')) or not os.path.exists(os.path.join(d, 'metadata.yaml')):
            continue
        if not all_runs and name in EXCLUDE:
            continue
        out.append(name)
    return out


def ensure_ros(args, runs):
    missing = [r for r in runs if not os.path.exists(
        os.path.join(args.input_cache, r + '_inputs.npz'))]
    if not missing or bag_reader.ros_available():
        return
    if os.environ.get('FTL_EVAL_REEXEC') or not os.path.exists(ROS_SETUP):
        sys.exit('rosbag2_py not importable; source /opt/ros/jazzy/setup.bash first')
    os.environ['FTL_EVAL_REEXEC'] = '1'
    cmd = 'source {} && exec python3 {}'.format(
        ROS_SETUP, ' '.join("'" + a.replace("'", "'\\''") + "'" for a in sys.argv))
    os.execvp('bash', ['bash', '-c', cmd])


def load_context(args, run):
    """Everything about one run that does not depend on the thresholds."""
    bag = os.path.join(args.bags, run)
    inputs = bag_reader.load_inputs(bag, args.input_cache)
    data = bag_reader.load_run(bag, args.cache)
    recorded = bag_reader.json_list(data, 'sensor_health')
    active = bag_reader.json_list(data, 'active_faults')
    gt = np.asarray(data.get('gt', np.zeros((0, 5))), float).reshape(-1, 5)
    gt = gt[ev.consistent_mask(gt[:, 0], gt[:, 1], args.max_offset)]
    run_start = float(gt[:, 1].min()) if len(gt) else math.nan
    run_end = float(gt[:, 1].max()) if len(gt) else math.nan
    intervals = ev.fault_intervals(active, run_end=run_end)
    stalls = []
    if recorded and not args.no_stall_repair:
        stalls = mc.recorder_stalls([m['stamp'] for m in recorded],
                                    data['sensor_health_recv'][:len(recorded)])
        for k in ('odom', 'imu', 'scan', 'fused'):
            inputs[k] = mc.repair_stalls(inputs[k], stalls)
    if recorded:
        ticks = [float(m['stamp']) for m in recorded]
    else:  # no recorded output: 20 Hz grid over the input span
        t0 = min(float(v[0, 0]) for v in inputs.values() if len(v))
        t1 = max(float(v[-1, 0]) for v in inputs.values() if len(v))
        ticks = list(np.arange(math.ceil(t0 * 20) / 20, t1, 0.05))
    pseudo = [{'stamp': t} for t in ticks]
    t_begin, t_end = ev.fp_time_bounds(pseudo, run_start, args.warmup)
    return {'run': run, 'scenario': ev.scenario_from_name(run), 'inputs': inputs,
            'recorded': recorded, 'intervals': intervals, 'stalls': stalls, 'ticks': ticks,
            't_begin': t_begin, 't_end': t_end}


def score(ctx, health, grace):
    det, n_fp, fp_rate, fp_list = ev.health_eval(health, ctx['intervals'], ctx['t_begin'],
                                                 ctx['t_end'], grace)
    return det, n_fp, fp_rate, fp_list


def fmt(v):
    if isinstance(v, float):
        return '' if math.isnan(v) else f'{v:.4f}'
    return v


def write_csv(path, rows, fields=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fields = fields or list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction='ignore', lineterminator='\n')
        w.writeheader()
        for r in rows:
            w.writerow({k: fmt(r.get(k, '')) for k in fields})
    print('wrote', os.path.relpath(path, ROOT))


# Worker globals (fork-inherited) so contexts are not pickled per task.
_CTX = {}
_ARGS = None


def _init_contexts(args, runs):
    global _ARGS
    _ARGS = args
    with ProcessPoolExecutor(args.jobs) as ex:
        for ctx in ex.map(_load_one, runs):
            _CTX[ctx['run']] = ctx


def _load_one(run):
    return load_context(_ARGS, run)


# ------------------------------------------------------------------ validate
def _validate_one(run_params):
    run, params = run_params
    ctx = _CTX[run]
    if not ctx['recorded']:
        return {'run': run, 'ticks': 0}
    rep = mc.replay(ctx['inputs'], ctx['ticks'], params)
    rec = {float(m['stamp']): m for m in ctx['recorded']}
    row = {'run': run, 'scenario': ctx['scenario'], 'ticks': len(rep)}
    same_all = 0
    for s in SENSORS:
        same = 0
        for m in rep:
            r = rec[m['stamp']]['sensors'].get(s, {})
            same += set(r.get('checks', [])) == set(m['sensors'][s]['checks'])
        row[f'agree_{s}'] = same / max(len(rep), 1)
    for m in rep:
        r = rec[m['stamp']]['sensors']
        same_all += all(set(r.get(s, {}).get('checks', [])) == set(m['sensors'][s]['checks'])
                        for s in SENSORS)
    row['agree_all'] = same_all / max(len(rep), 1)
    # Same detections / false positives as the recorded output?
    d_rep, fp_rep, _, _ = score(ctx, rep, _ARGS.grace)
    d_rec, fp_rec, _, _ = score(ctx, ctx['recorded'], _ARGS.grace)
    row['fp_recorded'] = fp_rec
    row['fp_replay'] = fp_rep
    row['detected_recorded'] = sum(d['detected'] for d in d_rec)
    row['detected_replay'] = sum(d['detected'] for d in d_rep)
    dd = [abs(a['delay'] - b['delay']) for a, b in zip(d_rep, d_rec)
          if a['detected'] and b['detected']]
    row['max_abs_delay_diff_s'] = max(dd) if dd else math.nan
    row['same_first_check'] = all(a['check'] == b['check'] for a, b in zip(d_rep, d_rec))
    return row


def cmd_validate(args, runs, params):
    rows = []
    with ProcessPoolExecutor(args.jobs) as ex:
        rows = list(ex.map(_validate_one, [(r, params) for r in runs]))
    rows = [r for r in rows if r.get('ticks')]
    write_csv(os.path.join(args.out, 'validation.csv'), rows)
    n = sum(r['ticks'] for r in rows)
    print(f'{len(rows)} runs, {n} ticks')
    for s in SENSORS + ('all',):
        a = sum(r[f'agree_{s}'] * r['ticks'] for r in rows) / n
        worst = min(rows, key=lambda r: r[f'agree_{s}'])
        print(f'  agreement {s:7s} {100 * a:7.3f} %   (worst {worst["run"]}: '
              f'{100 * worst[f"agree_{s}"]:.2f} %)')
    print('  detections equal:', sum(r['detected_recorded'] == r['detected_replay'] for r in rows),
          '/', len(rows), ' FP equal:', sum(r['fp_recorded'] == r['fp_replay'] for r in rows),
          '/', len(rows), ' same first check:', sum(bool(r['same_first_check']) for r in rows))
    dd = [r['max_abs_delay_diff_s'] for r in rows if not math.isnan(r['max_abs_delay_diff_s'])]
    print(f'  max |delay(replay) - delay(recorded)| = {max(dd):.3f} s')
    return rows


# ------------------------------------------------------------------ margins
def clean_mask(ctx, ticks, sensor, grace):
    t = np.asarray(ticks, float)
    m = (t >= ctx['t_begin']) & (t <= ctx['t_end'])
    for iv in ctx['intervals']:
        if iv['sensor'] == sensor:
            m &= ~((t >= iv['start']) & (t <= iv['end'] + grace))
    return m


def _margins_one(run_params):
    run, params = run_params
    ctx = _CTX[run]
    rep, trace = mc.replay(ctx['inputs'], ctx['ticks'], params, with_trace=True)
    t = [r['stamp'] for r in trace]
    sc = mc.consistency_scores(trace, params)
    hold = float(params['confirm_time'])
    row = {'run': run, 'scenario': ctx['scenario']}
    for key, sensor in (('imu_yaw', 'imu'), ('odom_yaw', 'odom'), ('slip', 'odom')):
        mask = clean_mask(ctx, t, sensor, _ARGS.grace)
        row[f'{key}_sustained_max'] = mc.sustained_max(t, sc[key], hold, mask)
        x = np.asarray(sc[key], float)[mask]
        x = x[np.isfinite(x)]
        row[f'{key}_p99'] = float(np.percentile(x, 99)) if len(x) else math.nan
    # Other per-sensor statistics on clean ticks (latency, rate) for reference.
    return row


def cmd_margins(args, runs, params, quiet=False):
    with ProcessPoolExecutor(args.jobs) as ex:
        rows = list(ex.map(_margins_one, [(r, params) for r in runs]))
    if not quiet:
        write_csv(os.path.join(args.out, 'margins.csv'), rows)
        for key, thr in (('imu_yaw', 'yaw_rate_threshold'), ('odom_yaw', 'yaw_rate_threshold'),
                         ('slip', 'linear_threshold')):
            worst = max(rows, key=lambda r: r[f'{key}_sustained_max'])
            print(f'  {key:9s} max sustained score on clean ticks = '
                  f'{worst[f"{key}_sustained_max"]:.4f} ({worst["run"]}) vs {thr} = {params[thr]}')
    return rows


# ------------------------------------------------------------------ sweep
SWEEP_TAU = (0.3, 0.5, 1.0)
SWEEP_GRID = {
    'yaw_rate_threshold': (0.02, 0.03, 0.04, 0.05, 0.06, 0.08),
    'yaw_rate_rel_threshold': (0.0, 0.1, 0.2),
    'linear_threshold': (0.02, 0.03, 0.04, 0.05),
    'linear_rel_threshold': (0.05, 0.1, 0.15),
}


def _base_one(run_params):
    """One full replay per (run, ema_tau): health of all checks + the EMA trace."""
    run, params = run_params
    ctx = _CTX[run]
    rep, trace = mc.replay(ctx['inputs'], ctx['ticks'], params, with_trace=True)
    # Self-check: the fast path reproduces the full replay's consistency checks.
    cons = mc.consistency_checks(trace, params)
    for m, act in zip(rep, cons):
        for s, cs in mc.CONSISTENCY_CHECKS.items():
            got = set(m['sensors'][s]['checks']) & set(cs)
            if 'no_data_yet' not in m['sensors'][s]['checks'] and got != act[s]:
                raise RuntimeError(f'fast path mismatch in {run} at {m["stamp"]}')
    return run, rep, trace


def _sweep_point(job):
    combo, params, bases = job
    p = dict(params)
    p.update(combo)
    res = {'n_fp': 0, 'fp_checks': {}, 'det': []}
    for run, (rep, trace) in bases.items():
        ctx = _CTX[run]
        health = mc.substitute_consistency(rep, mc.consistency_checks(trace, p))
        det, n_fp, _, fp_list = score(ctx, health, _ARGS.grace)
        res['n_fp'] += n_fp
        for _, s, c in fp_list:
            res['fp_checks'][f'{s}/{c}'] = res['fp_checks'].get(f'{s}/{c}', 0) + 1
        for d in det:
            res['det'].append((ctx['scenario'], run, d['fault'], d['detected'], d['delay']))
    return combo, res


def summarize_det(det, fp_minutes=None):
    """{scenario/fault: (n, missed, mean delay, std delay)}."""
    out = {}
    for sc, _, fault, detected, delay in det:
        out.setdefault(f'{sc}/{fault}', []).append(delay if detected else math.nan)
    s = {}
    for k, v in sorted(out.items()):
        m, sd, n = ev.mean_std(v)
        s[k] = (len(v), len(v) - n, m, sd)
    return s


def cmd_sweep(args, runs, params):
    rows = []
    for tau in SWEEP_TAU:
        p_tau = dict(params, ema_tau=tau)
        with ProcessPoolExecutor(args.jobs) as ex:
            bases = {run: (rep, trace) for run, rep, trace in
                     ex.map(_base_one, [(r, p_tau) for r in runs])}
        global _BASES
        _BASES = bases
        keys = list(SWEEP_GRID)
        combos = [dict(zip(keys, vals)) for vals in itertools.product(*SWEEP_GRID.values())]
        jobs = [(c, p_tau) for c in combos]
        with ProcessPoolExecutor(args.jobs) as ex:
            for combo, res in ex.map(_sweep_point_g, jobs, chunksize=4):
                s = summarize_det(res['det'])
                row = {'ema_tau': tau, **combo, 'fp_total': res['n_fp'],
                       'fp_checks': ';'.join(f'{k}:{v}' for k, v in sorted(res['fp_checks'].items()))}
                missed = 0
                for k, (n, miss, m, sd) in s.items():
                    row[f'{k}:missed'] = miss
                    row[f'{k}:delay'] = m
                    missed += miss
                row['missed_total'] = missed
                rows.append(row)
        print(f'tau={tau}: {len(combos)} combos done')
    write_csv(os.path.join(args.out, 'sweep.csv'), rows)
    return rows


_BASES = {}


def _sweep_point_g(job):
    combo, params = job
    return _sweep_point((combo, params, _BASES))


# ------------------------------------------------------------------ compare
def _replay_eval(run_params):
    run, params = run_params
    ctx = _CTX[run]
    rep = mc.replay(ctx['inputs'], ctx['ticks'], params)
    det, n_fp, fp_rate, fp_list = score(ctx, rep, _ARGS.grace)
    n_sys, _, _ = ev.false_positives(ev.check_onsets(rep), ctx['intervals'], ctx['t_begin'],
                                     ctx['t_end'], _ARGS.grace, sensors=('system',))
    minutes = (ctx['t_end'] - ctx['t_begin']) / 60.0
    return run, det, n_fp, minutes, fp_list, n_sys


def evaluate_params(args, runs, params):
    with ProcessPoolExecutor(args.jobs) as ex:
        return list(ex.map(_replay_eval, [(r, params) for r in runs]))


def scenario_table(results):
    """Per scenario/fault: runs, missed, delay mean/std; per scenario: FP and FP/min."""
    rows = []
    by_sc = {}
    for run, det, n_fp, minutes, _, n_sys in results:
        sc = ev.scenario_from_name(run)
        b = by_sc.setdefault(sc, {'runs': 0, 'fp': 0, 'sys': 0, 'min': 0.0, 'faults': {}})
        b['runs'] += 1
        b['sys'] += n_sys
        b['fp'] += n_fp
        b['min'] += minutes
        for d in det:
            b['faults'].setdefault(d['fault'], []).append(d['delay'] if d['detected'] else math.nan)
    for sc, b in sorted(by_sc.items()):
        faults = b['faults'] or {'-': []}
        for fault, delays in faults.items():
            m, sd, n = ev.mean_std(delays)
            rows.append({'scenario': sc, 'fault': fault, 'runs': b['runs'],
                         'missed': len(delays) - n, 'delay_mean': m, 'delay_std': sd,
                         'fp': b['fp'], 'system_warn_onsets': b['sys'], 'fp_per_min': b['fp'] / b['min'] if b['min'] else math.nan})
    return rows


def cmd_compare(args, runs):
    before = load_params(args.before)
    after = load_params(args.after)
    res_b = evaluate_params(args, runs, before)
    res_a = evaluate_params(args, runs, after)
    tb, ta = scenario_table(res_b), scenario_table(res_a)
    rows = []
    for b, a in zip(tb, ta):
        rows.append({'scenario': b['scenario'], 'fault': b['fault'], 'runs': b['runs'],
                     'missed_before': b['missed'], 'missed_after': a['missed'],
                     'delay_mean_before': b['delay_mean'], 'delay_std_before': b['delay_std'],
                     'delay_mean_after': a['delay_mean'], 'delay_std_after': a['delay_std'],
                     'fp_before': b['fp'], 'fp_after': a['fp'],
                     'system_onsets_before': b['system_warn_onsets'],
                     'system_onsets_after': a['system_warn_onsets'],
                     'fp_per_min_before': b['fp_per_min'], 'fp_per_min_after': a['fp_per_min']})
    write_csv(os.path.join(args.out, 'compare_per_scenario.csv'), rows)
    det_rows = []
    for tag, res in (('before', res_b), ('after', res_a)):
        for run, det, n_fp, minutes, fp_list, _ in res:
            for d in det:
                det_rows.append({'params': tag, 'run': run, **d})
            if fp_list:
                for t, s, c in fp_list:
                    det_rows.append({'params': tag, 'run': run, 'fault': 'FALSE_POSITIVE',
                                     'sensor': s, 'check': c, 'delay': t})
    write_csv(os.path.join(args.out, 'compare_detection.csv'), det_rows)
    print('| scenario | fault | runs | missed b->a | delay before (s) | delay after (s) '
          '| FP b->a | FP/min b->a | system WARN onsets b->a |')
    print('|---|---|---|---|---|---|---|---|---|')
    for r in rows:
        def ms(m, s):
            return '-' if math.isnan(m) else f'{m:.2f} ± {s:.2f}'
        print(f"| {r['scenario']} | {r['fault']} | {r['runs']} | {r['missed_before']} -> "
              f"{r['missed_after']} | {ms(r['delay_mean_before'], r['delay_std_before'])} | "
              f"{ms(r['delay_mean_after'], r['delay_std_after'])} | {r['fp_before']} -> "
              f"{r['fp_after']} | {r['fp_per_min_before']:.3f} -> {r['fp_per_min_after']:.3f} | "
              f"{r['system_onsets_before']} -> {r['system_onsets_after']} |")
    return rows


def main():
    args = parse_args()
    runs = find_runs(args.bags, args.all_runs)
    ensure_ros(args, runs)
    _init_contexts(args, runs)
    print(f'{len(runs)} runs' + ('' if args.all_runs else f' (excluded: {len(EXCLUDE)})'))
    if args.cmd == 'validate':
        cmd_validate(args, runs, load_params(args.params))
    elif args.cmd == 'margins':
        cmd_margins(args, runs, load_params(args.params))
    elif args.cmd == 'sweep':
        cmd_sweep(args, runs, load_params(args.params))
    elif args.cmd == 'compare':
        if not args.before:
            sys.exit('compare needs --before <yaml>')
        cmd_compare(args, runs)


if __name__ == '__main__':
    main()
