"""Offline evaluation of recorded runs (ROS-free, unit tested).

Everything here works on plain numpy arrays / dicts parsed from a bag by
``bag_reader.py``; no rclpy import, so it runs and is tested without ROS.

Conventions
-----------
* Times are sim-time seconds (header stamps / the ``stamp`` field of the JSON
  topics), never wall time.
* Poses are (x, y, yaw) rows. Ground truth arrives in ``world`` and is converted
  to ``map`` with :func:`ftl_bringup.frames.world_to_map` (map origin = spawn
  pose). The EKF ``odom`` frame and the wheel-odometry frame also start at the
  spawn pose, so /odom, /wheel/odom and /amcl_pose are all compared with ground
  truth in ``map`` *without* alignment. SE(2)-aligned numbers are an optional
  extra and are always labelled ``*_aligned``.
* Fault labels: /fault_injector/active_faults JSON
  ``{scenario, stamp, t, active: [{name, sensor, type, field, start, end}]}``,
  ``start``/``end`` in scenario time (``stamp - t`` is the scenario origin).
* Health: /health_monitor/sensor_health JSON ``{stamp, sensors: {name: {level,
  checks}}, overall}`` (20 Hz) and /health_monitor/events JSON ``{stamp, sensor,
  from, to, checks}`` (published only on a *level* change).
"""

import math

import numpy as np

from ftl_bringup.frames import route_poses_in_map, world_to_map

FAULT_SENSORS = ('odom', 'imu', 'scan')     # sensor names used by both nodes
FLAG_LEVELS = ('WARN', 'ERROR')


# --------------------------------------------------------------- geometry
def yaw_from_quat(qx, qy, qz, qw):
    """Yaw of a quaternion (works on scalars or numpy arrays)."""
    return np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def poses_world_to_map(poses, spawn):
    """(N,3) world poses -> map poses, reusing frames.world_to_map."""
    poses = np.asarray(poses, dtype=float).reshape(-1, 3)
    out = np.empty_like(poses)
    for i, (x, y, yaw) in enumerate(poses):
        out[i] = world_to_map(x, y, yaw, *spawn)
    return out


def consistent_mask(recv, stamp, max_offset=1.0):
    """True where header stamp agrees with the bag receive time.

    Messages from a *different* simulator instance (a Gazebo left running from an
    earlier run) carry that instance's clock and are off by minutes; they must
    not be mixed into the trajectory.
    """
    recv, stamp = np.asarray(recv, float), np.asarray(stamp, float)
    return np.abs(recv - stamp) <= max_offset


def clean_series(t, poses):
    """Sort by time and drop duplicate stamps."""
    t = np.asarray(t, float)
    poses = np.asarray(poses, float).reshape(-1, 3)
    order = np.argsort(t, kind='stable')
    t, poses = t[order], poses[order]
    keep = np.ones(len(t), bool)
    keep[1:] = np.diff(t) > 0.0
    return t[keep], poses[keep]


def interpolate_poses(t_src, poses_src, t_query, max_gap=0.2):
    """Linear interpolation of (x, y, yaw) at ``t_query``.

    Yaw is unwrapped before interpolation. Rows are NaN outside the source time
    range or where the bracketing samples are more than ``max_gap`` s apart.
    """
    t_src, poses_src = clean_series(t_src, poses_src)
    t_query = np.asarray(t_query, float)
    out = np.full((len(t_query), 3), np.nan)
    if len(t_src) < 2 or len(t_query) == 0:
        return out
    yaw_u = np.unwrap(poses_src[:, 2])
    out[:, 0] = np.interp(t_query, t_src, poses_src[:, 0])
    out[:, 1] = np.interp(t_query, t_src, poses_src[:, 1])
    out[:, 2] = wrap(np.interp(t_query, t_src, yaw_u))
    idx = np.searchsorted(t_src, t_query)
    lo = np.clip(idx - 1, 0, len(t_src) - 1)
    hi = np.clip(idx, 0, len(t_src) - 1)
    exact = t_src[hi] == t_query
    gap = np.where(exact, 0.0, t_src[hi] - t_src[lo])
    bad = (t_query < t_src[0]) | (t_query > t_src[-1]) | (gap > max_gap)
    out[bad] = np.nan
    return out


def associate(est_t, est_poses, gt_t, gt_poses, max_gap=0.2):
    """Ground truth interpolated at the estimate stamps.

    Returns (t, est, gt) restricted to stamps where ground truth is available.
    """
    est_t, est_poses = clean_series(est_t, est_poses)
    gt_i = interpolate_poses(gt_t, gt_poses, est_t, max_gap)
    ok = np.isfinite(gt_i).all(axis=1) & np.isfinite(est_poses).all(axis=1)
    return est_t[ok], est_poses[ok], gt_i[ok]


def pose_errors(est, gt):
    """Per-sample position error (m) and absolute yaw error (rad)."""
    est, gt = np.asarray(est, float).reshape(-1, 3), np.asarray(gt, float).reshape(-1, 3)
    pos = np.hypot(est[:, 0] - gt[:, 0], est[:, 1] - gt[:, 1])
    yaw = np.abs(wrap(est[:, 2] - gt[:, 2]))
    return pos, yaw


def error_stats(pos_err, yaw_err, mask=None):
    """ATE statistics; NaN when there are no samples."""
    pos_err, yaw_err = np.asarray(pos_err, float), np.asarray(yaw_err, float)
    if mask is not None:
        pos_err, yaw_err = pos_err[mask], yaw_err[mask]
    n = int(len(pos_err))
    if n == 0:
        return {'n': 0, 'ate_rmse': math.nan, 'mean': math.nan, 'max': math.nan,
                'final': math.nan, 'yaw_rmse': math.nan}
    return {
        'n': n,
        'ate_rmse': float(np.sqrt(np.mean(pos_err ** 2))),
        'mean': float(np.mean(pos_err)),
        'max': float(np.max(pos_err)),
        'final': float(pos_err[-1]),
        'yaw_rmse': float(np.sqrt(np.mean(yaw_err ** 2))),
    }


def align_se2(est_xy, gt_xy):
    """Least-squares rotation + translation (no scale) mapping est onto gt.

    Returns (theta, tx, ty). 2-D Umeyama / Kabsch.
    """
    a, b = np.asarray(est_xy, float)[:, :2], np.asarray(gt_xy, float)[:, :2]
    if len(a) < 2:
        return 0.0, 0.0, 0.0
    ma, mb = a.mean(axis=0), b.mean(axis=0)
    a0, b0 = a - ma, b - mb
    sxx = np.sum(a0[:, 0] * b0[:, 0] + a0[:, 1] * b0[:, 1])
    sxy = np.sum(a0[:, 0] * b0[:, 1] - a0[:, 1] * b0[:, 0])
    th = math.atan2(sxy, sxx)
    c, s = math.cos(th), math.sin(th)
    tx = mb[0] - (c * ma[0] - s * ma[1])
    ty = mb[1] - (s * ma[0] + c * ma[1])
    return th, float(tx), float(ty)


def apply_se2(poses, theta, tx, ty):
    p = np.asarray(poses, float).reshape(-1, 3)
    c, s = math.cos(theta), math.sin(theta)
    out = np.empty_like(p)
    out[:, 0] = c * p[:, 0] - s * p[:, 1] + tx
    out[:, 1] = s * p[:, 0] + c * p[:, 1] + ty
    out[:, 2] = wrap(p[:, 2] + theta)
    return out


# ----------------------------------------------------------- fault labels
def fault_intervals(active_msgs, run_end=None):
    """Fault intervals in sim time from active_faults messages.

    active_msgs: iterable of parsed JSON dicts. Uses the exact ``start``/``end``
    (scenario time) plus the scenario origin ``stamp - t``. A fault with
    ``end: null`` lasts until ``run_end``. Returns a list sorted by start of
    dicts {name, sensor, type, start, end, t_start, t_end} (t_* = scenario time).
    Only faults that were actually seen active are returned.
    """
    origin = None
    seen = {}
    for m in active_msgs:
        if m.get('t') is None:
            continue
        if origin is None:
            origin = float(m['stamp']) - float(m['t'])
        for f in m.get('active') or []:
            seen.setdefault(f['name'], f)
    out = []
    for name, f in seen.items():
        t_start = float(f['start'])
        t_end = None if f.get('end') is None else float(f['end'])
        end = origin + t_end if t_end is not None else (run_end if run_end is not None else math.inf)
        out.append({'name': name, 'sensor': f['sensor'], 'type': f['type'],
                    'start': origin + t_start, 'end': end,
                    't_start': t_start, 't_end': t_end})
    out.sort(key=lambda d: (d['start'], d['name']))
    return out


def scenario_origin(active_msgs):
    for m in active_msgs:
        if m.get('t') is not None:
            return float(m['stamp']) - float(m['t'])
    return None


def window_masks(t, intervals, post_window=30.0):
    """(in_fault, post_fault) boolean masks over the times ``t``.

    post_fault = within ``post_window`` s after the end of a fault and not inside
    any fault.
    """
    t = np.asarray(t, float)
    in_fault = np.zeros(len(t), bool)
    post = np.zeros(len(t), bool)
    for iv in intervals:
        in_fault |= (t >= iv['start']) & (t <= iv['end'])
        if math.isfinite(iv['end']):
            post |= (t > iv['end']) & (t <= iv['end'] + post_window)
    return in_fault, post & ~in_fault


# --------------------------------------------------------------- health
def check_onsets(health_msgs, sensors=None):
    """Turn sensor_health samples into flag onsets.

    An onset is a (stamp, sensor, check) where ``check`` becomes active on
    ``sensor`` (it was not in that sensor's check list in the previous sample).
    Unlike /health_monitor/events (level changes only), this also sees a new
    check appearing while the sensor is already WARN. ``no_data_yet`` is ignored.
    """
    prev = {}
    out = []
    for m in health_msgs:
        t = float(m['stamp'])
        for name, st in (m.get('sensors') or {}).items():
            if sensors is not None and name not in sensors:
                continue
            checks = set(st.get('checks') or []) - {'no_data_yet'}
            for c in sorted(checks - prev.get(name, set())):
                out.append((t, name, c))
            prev[name] = checks
    return out


def event_flags(event_msgs):
    """(stamp, sensor, checks) of /health_monitor/events that raise a sensor to WARN/ERROR."""
    rank = {None: -1, 'STALE': -1, 'OK': 0, 'WARN': 1, 'ERROR': 2}
    out = []
    for e in event_msgs:
        if e.get('to') in FLAG_LEVELS and rank.get(e.get('to'), 0) > rank.get(e.get('from'), 0):
            out.append((float(e['stamp']), e['sensor'], list(e.get('checks') or [])))
    return out


def detect(intervals, onsets, events=None, grace=5.0):
    """One row per fault instance.

    Detected = first onset on the faulted sensor with start <= stamp <= end + grace.
    Also reported: the first /health_monitor/events level raise on that sensor
    (``delay_event``), and the first onset on *any* health entry incl. ``system``
    and ``fused`` (``delay_any``), since some faults are only flagged there.
    """
    rows = []
    for iv in intervals:
        lo, hi = iv['start'], iv['end'] + grace
        own = [o for o in onsets if o[1] == iv['sensor'] and lo <= o[0] <= hi]
        anyo = [o for o in onsets if lo <= o[0] <= hi]
        ev = [e for e in (events or []) if e[1] == iv['sensor'] and lo <= e[0] <= hi]
        row = {
            'fault': iv['name'], 'sensor': iv['sensor'], 'type': iv['type'],
            't_start': iv['t_start'], 't_end': iv['t_end'],
            'detected': bool(own),
            'delay': own[0][0] - lo if own else math.nan,
            'check': own[0][2] if own else '',
            'detected_in_fault': bool(own) and own[0][0] <= iv['end'],
            'delay_event': ev[0][0] - lo if ev else math.nan,
            'delay_any': anyo[0][0] - lo if anyo else math.nan,
            'any_sensor': f'{anyo[0][1]}/{anyo[0][2]}' if anyo else '',
        }
        rows.append(row)
    return rows


def false_positives(onsets, intervals, t_begin, t_end, grace=5.0,
                    sensors=FAULT_SENSORS):
    """Onsets on ``sensors`` outside every fault window (+grace) *on that sensor*.

    Only onsets in [t_begin, t_end] are considered (t_begin skips the start-up
    transient). Returns (count, per_minute, list of onsets).
    """
    fps = []
    for t, s, c in onsets:
        if s not in sensors or t < t_begin or t > t_end:
            continue
        if any(iv['sensor'] == s and iv['start'] <= t <= iv['end'] + grace for iv in intervals):
            continue
        fps.append((t, s, c))
    minutes = max(t_end - t_begin, 1e-9) / 60.0
    return len(fps), len(fps) / minutes, fps


def fp_time_bounds(health_msgs, run_start, warmup=5.0):
    """(t_begin, t_end) of the false-positive window, as used by evaluate_run."""
    first_health = float(health_msgs[0]['stamp']) if health_msgs else run_start
    t_begin = max(first_health, run_start if math.isfinite(run_start) else first_health) + warmup
    t_end = float(health_msgs[-1]['stamp']) if health_msgs else math.nan
    return t_begin, t_end


def health_eval(health_msgs, intervals, t_begin, t_end, grace=5.0, event_msgs=()):
    """Detection rows and sensor false positives of one run (same rules as evaluate_run).

    Returns (detection_rows, n_fp, fp_per_min, fp_list).
    """
    onsets = check_onsets(health_msgs)
    det = detect(intervals, onsets, event_flags(event_msgs), grace)
    n_fp, fp_rate, fp_list = false_positives(onsets, intervals, t_begin, t_end, grace)
    return det, n_fp, fp_rate, fp_list


# --------------------------------------------------------- task success
def route_progress(gt_t, gt_map, waypoints, laps, tol=0.30):
    """Waypoints reached in order (ground truth, map frame).

    ``waypoints`` are (x, y[, yaw]) in map. Returns dict {success, laps_completed,
    waypoints_reached, waypoints_total, t_done}.
    """
    seq = [w for _ in range(laps) for w in waypoints]
    k = 0
    t_done = math.nan
    xy = np.asarray(gt_map, float).reshape(-1, 3)[:, :2]
    for i in range(len(xy)):
        if k >= len(seq):
            break
        if math.hypot(xy[i, 0] - seq[k][0], xy[i, 1] - seq[k][1]) <= tol:
            k += 1
            if k == len(seq):
                t_done = float(gt_t[i])
    n = len(waypoints)
    return {'success': k == len(seq), 'laps_completed': k // n if n else 0,
            'waypoints_reached': k, 'waypoints_total': len(seq), 't_done': t_done}


def route_from_yaml(route_cfg, spawn):
    """(waypoints_in_map, laps) from the ``route:`` mapping of a route YAML."""
    return route_poses_in_map(route_cfg, *spawn), int(route_cfg.get('laps', 1))


# ------------------------------------------------------------ aggregation
def mean_std(values):
    v = np.asarray([x for x in values if x is not None and np.isfinite(x)], float)
    if len(v) == 0:
        return math.nan, math.nan, 0
    return float(v.mean()), float(v.std(ddof=1)) if len(v) > 1 else 0.0, int(len(v))


# ----------------------------------------------------------- whole run
ESTIMATORS = ('odom', 'wheel', 'amcl')
ESTIMATOR_TOPICS = {'odom': '/odom', 'wheel': '/wheel/odom', 'amcl': '/amcl_pose'}


def scenario_from_name(run_name):
    """``<scenario>_YYYYMMDD_HHMMSS`` or ``<scenario>_runNN`` -> scenario."""
    import re
    m = re.match(r'^(.*?)_(\d{8}_\d{6}|run\d+)$', run_name)
    return m.group(1) if m else run_name


def evaluate_run(data, spawn, waypoints, laps, run_summary=None, *, grace=5.0,
                 post_window=30.0, warmup=5.0, tol=0.30, max_offset=1.0, align=True,
                 active_msgs=(), health_msgs=(), event_msgs=()):
    """Evaluate one run.

    data: dict of (N,5) arrays [recv, stamp, x, y, yaw] for 'gt', 'odom', 'wheel',
    'amcl' (missing keys allowed). The *_msgs are parsed JSON dicts.
    Returns (row, detection_rows, series) where series holds the time series
    needed for plotting.
    """
    row = {}
    gt = np.asarray(data.get('gt', np.zeros((0, 5))), float).reshape(-1, 5)
    ok = consistent_mask(gt[:, 0], gt[:, 1], max_offset)
    row['foreign_msg_frac'] = float(1.0 - ok.mean()) if len(gt) else math.nan
    gt = gt[ok]
    gt_t, gt_w = clean_series(gt[:, 1], gt[:, 2:5])
    gt_map = poses_world_to_map(gt_w, spawn) if len(gt_w) else np.zeros((0, 3))
    run_end = float(gt_t[-1]) if len(gt_t) else math.nan
    run_start = float(gt_t[0]) if len(gt_t) else math.nan
    origin = scenario_origin(active_msgs)
    if origin is None:
        origin = run_start
    intervals = fault_intervals(active_msgs, run_end=run_end)
    row['duration_s'] = run_end - run_start
    row['n_faults'] = len(intervals)
    series = {'origin': origin, 'gt_t': gt_t, 'gt_map': gt_map, 'intervals': intervals}

    for key in ESTIMATORS:
        arr = np.asarray(data.get(key, np.zeros((0, 5))), float).reshape(-1, 5)
        arr = arr[consistent_mask(arr[:, 0], arr[:, 1], max_offset)]
        t, est, ref = associate(arr[:, 1], arr[:, 2:5], gt_t, gt_map) if len(arr) else \
            (np.zeros(0), np.zeros((0, 3)), np.zeros((0, 3)))
        pos, yaw = pose_errors(est, ref)
        in_f, post = window_masks(t, intervals, post_window)
        for name, mask in (('', None), ('fault_', in_f), ('post_', post)):
            st = error_stats(pos, yaw, mask)
            for k, v in st.items():
                if name and k not in ('ate_rmse', 'max', 'n'):
                    continue
                row[f'{key}_{name}{k}'] = v
        if align and len(est) >= 3:
            th, tx, ty = align_se2(est, ref)
            pa, ya = pose_errors(apply_se2(est, th, tx, ty), ref)
            row[f'{key}_ate_rmse_aligned'] = error_stats(pa, ya)['ate_rmse']
        elif align:
            row[f'{key}_ate_rmse_aligned'] = math.nan
        series[key] = (t, est, pos)

    # health monitor
    onsets = check_onsets(health_msgs)
    events = event_flags(event_msgs)
    det = detect(intervals, onsets, events, grace)
    first_health = float(health_msgs[0]['stamp']) if health_msgs else run_start
    t_begin = max(first_health, run_start if math.isfinite(run_start) else first_health) + warmup
    t_stop = float(health_msgs[-1]['stamp']) if health_msgs else run_end
    n_fp, fp_rate, fp_list = false_positives(onsets, intervals, t_begin, t_stop, grace)
    n_fp_sys, _, _ = false_positives(onsets, intervals, t_begin, t_stop, grace,
                                     sensors=('system', 'fused'))
    row['n_detected'] = sum(d['detected'] for d in det)
    delays = [d['delay'] for d in det if d['detected']]
    row['detection_delay_mean'] = float(np.mean(delays)) if delays else math.nan
    row['fp_count'] = n_fp
    row['fp_per_min'] = fp_rate if health_msgs else math.nan
    row['fp_system_count'] = n_fp_sys
    row['fp_checks'] = ';'.join(f'{s}/{c}' for _, s, c in fp_list)
    series['fp'] = fp_list

    # task success
    prog = route_progress(gt_t, gt_map, waypoints, laps, tol)
    row['success_gt'] = prog['success']
    row['waypoints_reached_gt'] = f"{prog['waypoints_reached']}/{prog['waypoints_total']}"
    if run_summary is not None:
        row['success'] = bool(run_summary.get('success'))
        row['success_source'] = 'run_summary'
        row['laps_completed'] = run_summary.get('laps_completed')
        row['abort_reason'] = run_summary.get('abort_reason', '')
    else:
        row['success'] = prog['success']
        row['success_source'] = 'ground_truth'
        row['laps_completed'] = prog['laps_completed']
        row['abort_reason'] = ''
    row['route_time_s'] = prog['t_done'] - origin if math.isfinite(prog['t_done']) else math.nan
    return row, det, series
