"""ROS-free replica of the health monitor node's evaluation loop, for offline replay.

``health_monitor_node.py`` wires ROS callbacks and a timer to the pure checks in
``checks.py``. This module reproduces exactly the same calls (same per-sensor
state, same 20 Hz evaluation order, same EMA-on-tick consistency voting, same
debounces) without rclpy, so recorded input topics can be fed through it and
thresholds can be tuned offline.

Keep it in sync with the node: any change to ``HealthMonitor._on_sensor``,
``_evaluate`` or ``_consistency`` must be mirrored here. The replay CLI
(scripts/replay_health.py --validate) compares this replica against the
sensor_health recorded from the real node.

Parameters are a flat dict with the node's parameter names (dotted for nested
ones, e.g. ``imu.timeout``, ``spike_floor.odom_linear_x``); see DEFAULTS.
"""

import math
import statistics

from ftl_health_monitor.checks import (ERROR, LEVEL_NAMES, OK, STALE, WARN, Debounce, Ema,
                                       FrozenDetector, RateTracker, SpikeDetector,
                                       vote_three)

# Same defaults as HealthMonitor.declare_parameter / SENSORS in the node.
DEFAULTS = {
    'eval_rate': 20.0,
    'confirm_time': 0.5,
    'clear_time': 2.0,
    'rate_window': 2.0,
    'min_rate_ratio': 0.6,
    'max_latency': 0.15,
    'spike_window_size': 40,
    'spike_k': 6.0,
    'spike_count_window': 2.0,
    'spike_max_count': 3,
    'ema_tau': 0.3,
    'cmd_timeout': 1.0,
    'yaw_rate_threshold': 0.08,
    'yaw_rate_rel_threshold': 0.2,
    'linear_threshold': 0.04,
    'linear_rel_threshold': 0.15,
    'odom.expected_rate': 30.0, 'odom.timeout': 0.3, 'odom.frozen_count': 15,
    'imu.expected_rate': 100.0, 'imu.timeout': 0.1, 'imu.frozen_count': 30,
    'scan.expected_rate': 5.0, 'scan.timeout': 0.8, 'scan.frozen_count': 4,
    'fused.expected_rate': 30.0, 'fused.timeout': 0.3, 'fused.frozen_count': 0,
    'spike_floor.odom_linear_x': 0.15,
    'spike_floor.odom_angular_z': 0.3,
    'spike_floor.imu_angular_velocity_z': 0.3,
}
SENSOR_NAMES = ('odom', 'imu', 'scan', 'fused')
CHECK_LEVELS = {
    'timeout': ERROR,
    'low_rate': WARN,
    'high_latency': WARN,
    'frozen': ERROR,
    'spikes': WARN,
    'yaw_rate_vote': ERROR,
    'linear_velocity_vs_cmd': ERROR,
    'yaw_rate_unattributed': WARN,
    'cmd_tracking': WARN,
}
# Checks whose raw condition comes from _consistency (affected by the voting params).
CONSISTENCY_CHECKS = {
    'odom': ('yaw_rate_vote', 'linear_velocity_vs_cmd'),
    'imu': ('yaw_rate_vote',),
    'system': ('yaw_rate_unattributed', 'cmd_tracking'),
}
TRACE_KEYS = ('odom_wz', 'imu_wz', 'cmd_wz', 'odom_vx', 'cmd_vx')


def flatten_params(tree, prefix=''):
    """Nested ``ros__parameters`` mapping -> flat dict with dotted keys."""
    out = {}
    for k, v in tree.items():
        key = f'{prefix}{k}'
        if isinstance(v, dict):
            out.update(flatten_params(v, key + '.'))
        else:
            out[key] = v
    return out


def params_from_yaml_dict(doc, node='health_monitor'):
    """DEFAULTS overridden by a loaded health_monitor.yaml document."""
    p = dict(DEFAULTS)
    p.update(flatten_params(doc[node]['ros__parameters']))
    return p


class SensorState:
    """Same as health_monitor_node.SensorState."""

    def __init__(self, name, expected_rate, timeout, min_rate_ratio, max_latency,
                 frozen_n, rate_window, confirm, clear):
        self.name = name
        self.expected_rate = expected_rate
        self.timeout = timeout
        self.min_rate_ratio = min_rate_ratio
        self.max_latency = max_latency
        self.rate = RateTracker(rate_window)
        self.latencies = []
        self.last_rx = None
        self.frozen = FrozenDetector(frozen_n, ignore_all_zero=(name != 'scan')) \
            if frozen_n > 0 else None
        self.spikes = {}
        self.raw = {}
        self.debounce = {}
        self.confirm = confirm
        self.clear = clear
        self.metrics = {}
        self.level = STALE

    def received(self, t, stamp_sec):
        self.last_rx = t
        self.rate.add(t)
        self.latencies.append(t - stamp_sec)
        if len(self.latencies) > 20:
            self.latencies.pop(0)

    def set_raw(self, check, value):
        self.raw[check] = value

    def evaluate(self, t):
        if self.last_rx is None:
            self.level = STALE
            return STALE, ['no_data_yet']
        active = []
        for check, cond in self.raw.items():
            if check not in self.debounce:
                confirm = 0.0 if check == 'timeout' else self.confirm
                self.debounce[check] = Debounce(confirm, self.clear)
            if self.debounce[check].update(bool(cond), t):
                active.append(check)
        self.level = max([CHECK_LEVELS[c] for c in active], default=OK)
        return self.level, sorted(active)


class HealthCore:
    """The node's state and evaluation without ROS.

    Feed messages with :meth:`on_odom`, :meth:`on_imu`, :meth:`on_scan`,
    :meth:`on_fused`, :meth:`on_cmd` (t = receive time, sim seconds) and call
    :meth:`evaluate` at the timer ticks. ``evaluate`` returns the same dict the
    node publishes on /health_monitor/sensor_health; ``self.trace`` holds the
    EMA values used by the consistency vote at that tick (None = not fresh).
    """

    def __init__(self, params=None):
        p = dict(DEFAULTS)
        p.update(params or {})
        self.p = p
        self.sensors = {}
        for name in SENSOR_NAMES:
            self.sensors[name] = SensorState(
                name, float(p[f'{name}.expected_rate']), float(p[f'{name}.timeout']),
                float(p['min_rate_ratio']), float(p['max_latency']),
                int(p[f'{name}.frozen_count']), float(p['rate_window']),
                float(p['confirm_time']), float(p['clear_time']))

        def mk_spike(floor):
            return SpikeDetector(int(p['spike_window_size']), float(p['spike_k']),
                                 float(floor), float(p['spike_count_window']))
        self.sensors['odom'].spikes = {
            'linear_x': mk_spike(p['spike_floor.odom_linear_x']),
            'angular_z': mk_spike(p['spike_floor.odom_angular_z']),
        }
        self.sensors['imu'].spikes = {
            'angular_velocity_z': mk_spike(p['spike_floor.imu_angular_velocity_z']),
        }
        self.system = SensorState('system', 1.0, math.inf, 0.0, math.inf, 0, 1.0,
                                  float(p['confirm_time']), float(p['clear_time']))
        self.system.last_rx = 0.0
        self.latest = {}
        tau = float(p['ema_tau'])
        self.ema = {k: Ema(tau) for k in TRACE_KEYS}
        self.prev_levels = {}
        self.trace = {}

    # ------------------------------------------------------------ callbacks
    def _received(self, name, t, stamp, payload):
        s = self.sensors[name]
        s.received(t, stamp)
        if s.frozen is not None and payload is not None:
            s.frozen.add(payload)

    def on_odom(self, t, stamp, vx, wz):
        s = self.sensors['odom']
        s.received(t, stamp)
        s.spikes['linear_x'].add(vx, t)
        s.spikes['angular_z'].add(wz, t)
        self.latest['odom_vx'] = (vx, t)
        self.latest['odom_wz'] = (wz, t)
        if s.frozen is not None:
            s.frozen.add((vx, wz))

    def on_imu(self, t, stamp, avx, avy, avz, lax, lay, laz):
        s = self.sensors['imu']
        s.received(t, stamp)
        s.spikes['angular_velocity_z'].add(avz, t)
        self.latest['imu_wz'] = (avz, t)
        if s.frozen is not None:
            s.frozen.add((avx, avy, avz, lax, lay, laz))

    def on_scan(self, t, stamp, ranges_hash):
        self._received('scan', t, stamp, (ranges_hash,))

    def on_fused(self, t, stamp):
        self._received('fused', t, stamp, None)

    def on_cmd(self, t, vx, wz):
        self.latest['cmd_vx'] = (vx, t)
        self.latest['cmd_wz'] = (wz, t)

    # ----------------------------------------------------------- evaluation
    def evaluate(self, t):
        if t <= 0.0:
            return None
        p = self.p
        for s in self.sensors.values():
            if s.last_rx is None:
                continue
            age = t - s.last_rx
            rate = s.rate.rate(t)
            latency = statistics.median(s.latencies) if s.latencies else 0.0
            timed_out = age > s.timeout
            s.set_raw('timeout', timed_out)
            s.set_raw('low_rate', (not timed_out) and rate < s.min_rate_ratio * s.expected_rate)
            s.set_raw('high_latency', (not timed_out) and latency > s.max_latency)
            if s.frozen is not None:
                s.set_raw('frozen', (not timed_out) and s.frozen.frozen())
            if s.spikes:
                n_spikes = sum(d.count(t) for d in s.spikes.values())
                s.set_raw('spikes', n_spikes > int(p['spike_max_count']))
                s.metrics['spikes_in_window'] = n_spikes
            s.metrics.update({'age_s': age, 'rate_hz': rate, 'latency_s': latency})

        self._consistency(t)

        summary = {'stamp': t, 'sensors': {}}
        all_states = dict(self.sensors)
        all_states['system'] = self.system
        for name, s in all_states.items():
            level, checks = s.evaluate(t)
            summary['sensors'][name] = {'level': LEVEL_NAMES[level], 'checks': checks}
            self.prev_levels[name] = level
        rank = {OK: 0, STALE: 1, WARN: 2, ERROR: 3}
        levels = [v for k, v in self.prev_levels.items() if k != 'system']
        worst = max(levels, key=rank.get, default=STALE)
        summary['overall'] = LEVEL_NAMES[worst]
        return summary

    def _fresh(self, key, t, max_age):
        item = self.latest.get(key)
        if item is None or t - item[1] > max_age:
            return None
        return self.ema[key].add(item[0], t)

    def _consistency(self, t):
        p = self.p
        odom, imu = self.sensors['odom'], self.sensors['imu']
        cmd_timeout = float(p['cmd_timeout'])
        odom_wz = self._fresh('odom_wz', t, odom.timeout)
        imu_wz = self._fresh('imu_wz', t, imu.timeout)
        cmd_wz = self._fresh('cmd_wz', t, cmd_timeout)
        odom_vx = self._fresh('odom_vx', t, odom.timeout)
        cmd_vx = self._fresh('cmd_vx', t, cmd_timeout)
        self.trace = {'odom_wz': odom_wz, 'imu_wz': imu_wz, 'cmd_wz': cmd_wz,
                      'odom_vx': odom_vx, 'cmd_vx': cmd_vx}
        raw = consistency_raw(odom_wz, imu_wz, cmd_wz, odom_vx, cmd_vx, p)
        odom.set_raw('yaw_rate_vote', raw['odom_yaw'])
        imu.set_raw('yaw_rate_vote', raw['imu_yaw'])
        self.system.set_raw('yaw_rate_unattributed', raw['unattributed'])
        self.system.set_raw('cmd_tracking', raw['cmd_bad'])
        odom.set_raw('linear_velocity_vs_cmd', raw['slip'])


def consistency_raw(odom_wz, imu_wz, cmd_wz, odom_vx, cmd_vx, p):
    """Raw (undebounced) consistency conditions; the body of the node's _consistency.

    Inputs are the EMA values (None when the source is not fresh).
    """
    odom_suspect = imu_suspect = unattributed = cmd_bad = False
    if odom_wz is not None and imu_wz is not None:
        if cmd_wz is not None:
            thr = float(p['yaw_rate_threshold']) + float(p['yaw_rate_rel_threshold']) * abs(cmd_wz)
            suspect, _ = vote_three(odom_wz, imu_wz, cmd_wz, thr)
            odom_suspect = suspect == 'a'
            imu_suspect = suspect == 'b'
            cmd_bad = suspect == 'c'
            unattributed = suspect == 'ambiguous'
        else:
            unattributed = abs(odom_wz - imu_wz) > float(p['yaw_rate_threshold'])
    slip = False
    if odom_vx is not None and cmd_vx is not None:
        thr = float(p['linear_threshold']) + float(p['linear_rel_threshold']) * abs(cmd_vx)
        slip = abs(odom_vx - cmd_vx) > thr
    return {'odom_yaw': odom_suspect, 'imu_yaw': imu_suspect, 'unattributed': unattributed,
            'cmd_bad': cmd_bad, 'slip': slip}


# ------------------------------------------------------------------ replay
def merge_streams(streams):
    """Time-ordered (t, kind, row) from {'odom': rows, 'imu': rows, ...}.

    Rows follow ftl_bringup.bag_reader.INPUT_COLS (column 0 = receive time).
    Ties keep a stable order (odom, imu, scan, fused, cmd).
    """
    events = []
    for order, kind in enumerate(('odom', 'imu', 'scan', 'fused', 'cmd')):
        for row in streams.get(kind, ()):
            events.append((float(row[0]), order, kind, row))
    events.sort(key=lambda e: (e[0], e[1]))
    return [(t, kind, row) for t, _, kind, row in events]


def recorder_stalls(health_stamps, health_recv, min_lag=0.05):
    """Intervals where the bag recorder stalled, from the node's own output.

    The node stamps each sensor_health message with its sim time; the recorder
    stores its own receive time. ``recv - stamp`` is a few ms normally; a larger
    value means the recorder buffered messages and wrote them late, so the
    receive times of *all* topics in that interval are too late. Returns merged
    [(start, end)] intervals.
    """
    out = []
    for st, rv in zip(health_stamps, health_recv):
        st, rv = float(st), float(rv)
        if rv - st <= min_lag:
            continue
        if out and st <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], rv))
        else:
            out.append((st, rv))
    return out


def repair_stalls(rows, stalls, has_stamp=True, ref_n=20):
    """Estimate true receive times of messages written late by a stalled recorder.

    rows: (N, k) array-like, column 0 = receive time, column 1 = header stamp
    (when ``has_stamp``). A message received inside a stall interval gets
    ``min(recv, max(start, stamp + offset))`` where offset is the median
    ``recv - stamp`` of the ``ref_n`` messages before the stall; this keeps a
    deliberate constant offset (delay / stamp_offset faults) intact. Messages
    without a header stamp (cmd_vel) are left unchanged. Returns a new list of
    rows, re-sorted by receive time.
    """
    rows = [list(map(float, r)) for r in rows]
    if not stalls or not has_stamp or not rows:
        return rows
    for start, end in stalls:
        before = [r[0] - r[1] for r in rows if r[0] <= start][-ref_n:]
        if not before:
            continue
        offset = statistics.median(before)
        for r in rows:
            if start < r[0] <= end:
                r[0] = min(r[0], max(start, r[1] + offset))
    rows.sort(key=lambda r: r[0])
    return rows


def replay(streams, ticks, params=None, with_trace=False, lag=0.0):
    """Run HealthCore over recorded inputs.

    streams: {kind: iterable of rows} (see merge_streams). ticks: increasing
    evaluation times. Messages received strictly before ``tick - lag`` are
    processed before it: a message stamped with the same sim time as the timer
    tick reaches the node after the timer fired (the sim clock arrives first),
    which is what matches the recorded node output best (lag=0). Returns a list of
    sensor_health dicts (and the per-tick EMA trace list when ``with_trace``).
    """
    core = HealthCore(params)
    events = merge_streams(streams)
    out, trace = [], []
    i, n = 0, len(events)
    for tick in ticks:
        tick = float(tick)
        while i < n and events[i][0] < tick - lag:
            t, kind, r = events[i]
            if kind == 'odom':
                core.on_odom(t, float(r[1]), float(r[2]), float(r[3]))
            elif kind == 'imu':
                core.on_imu(t, *(float(v) for v in r[1:8]))
            elif kind == 'scan':
                core.on_scan(t, float(r[1]), float(r[2]))
            elif kind == 'fused':
                core.on_fused(t, float(r[1]))
            else:
                core.on_cmd(t, float(r[1]), float(r[2]))
            i += 1
        summary = core.evaluate(tick)
        if summary is None:
            continue
        out.append(summary)
        if with_trace:
            trace.append(dict(core.trace, stamp=tick))
    return (out, trace) if with_trace else out


def consistency_checks(trace, params):
    """Debounced consistency checks from an EMA trace (fast threshold sweep).

    Equivalent to what HealthCore does for the CONSISTENCY_CHECKS given the same
    EMA values (the EMA does not depend on the thresholds, only on ema_tau and
    the timeouts). Returns a list (one per trace row) of
    {sensor: set(active consistency checks)}.
    """
    confirm, clear = float(params['confirm_time']), float(params['clear_time'])
    deb = {(s, c): Debounce(confirm, clear)
           for s, cs in CONSISTENCY_CHECKS.items() for c in cs}
    key = {('odom', 'yaw_rate_vote'): 'odom_yaw', ('imu', 'yaw_rate_vote'): 'imu_yaw',
           ('odom', 'linear_velocity_vs_cmd'): 'slip',
           ('system', 'yaw_rate_unattributed'): 'unattributed',
           ('system', 'cmd_tracking'): 'cmd_bad'}
    out = []
    for row in trace:
        raw = consistency_raw(row['odom_wz'], row['imu_wz'], row['cmd_wz'],
                              row['odom_vx'], row['cmd_vx'], params)
        act = {s: set() for s in CONSISTENCY_CHECKS}
        for (s, c), d in deb.items():
            if d.update(bool(raw[key[(s, c)]]), float(row['stamp'])):
                act[s].add(c)
        out.append(act)
    return out


def consistency_scores(trace, params):
    """Per-tick statistics that the absolute consistency thresholds compete with.

    For a fixed relative threshold ``rel``, the raw conditions imply:
    * imu yaw_rate_vote  needs  min(|i-o|, |i-c|) - rel*|c| > yaw_rate_threshold
    * odom yaw_rate_vote needs  min(|o-i|, |o-c|) - rel*|c| > yaw_rate_threshold
    * linear_velocity_vs_cmd needs |ov-cv| - lin_rel*|cv| > linear_threshold
    (the vote also requires the other pair to agree, so these are upper bounds:
    an absolute threshold above the sustained maximum of the score can never fire).
    Returns {'imu_yaw': [...], 'odom_yaw': [...], 'slip': [...]} with NaN where a
    source is not fresh.
    """
    rel = float(params['yaw_rate_rel_threshold'])
    lrel = float(params['linear_rel_threshold'])
    out = {'imu_yaw': [], 'odom_yaw': [], 'slip': []}
    for r in trace:
        o, i, c = r['odom_wz'], r['imu_wz'], r['cmd_wz']
        if o is None or i is None or c is None:
            out['imu_yaw'].append(math.nan)
            out['odom_yaw'].append(math.nan)
        else:
            out['imu_yaw'].append(min(abs(i - o), abs(i - c)) - rel * abs(c))
            out['odom_yaw'].append(min(abs(o - i), abs(o - c)) - rel * abs(c))
        ov, cv = r['odom_vx'], r['cmd_vx']
        out['slip'].append(math.nan if ov is None or cv is None
                           else abs(ov - cv) - lrel * abs(cv))
    return out


def sustained_max(t, x, hold, mask=None):
    """Largest level that ``x`` stays above for at least ``hold`` s.

    max over windows [t_j, t_k] with t_k - t_j >= hold of min(x[j..k]); this is
    the highest threshold a Debounce(confirm=hold) on ``x > threshold`` would
    still raise on. NaN samples (and samples outside ``mask``) break a window.
    Returns -inf when no window qualifies.
    """
    best = -math.inf
    n = len(t)
    # Monotonic-deque sliding minimum over windows that just reach ``hold``.
    import collections
    dq = collections.deque()
    j = 0
    for k in range(n):
        ok = not (x[k] is None or math.isnan(x[k])) and (mask is None or mask[k])
        if not ok:
            dq.clear()
            j = k + 1
            continue
        while dq and x[dq[-1]] >= x[k]:
            dq.pop()
        dq.append(k)
        # shrink from the left while the window still spans >= hold
        while j < k and t[k] - t[j + 1] >= hold:
            j += 1
        while dq and dq[0] < j:
            dq.popleft()
        if t[k] - t[j] >= hold:
            best = max(best, x[dq[0]])
    return best


def substitute_consistency(health, cons):
    """Copy of ``health`` with the consistency checks replaced by ``cons``.

    Levels are recomputed from the resulting check lists. Used by the sweep to
    combine one full replay (all other checks) with re-thresholded voting.
    """
    out = []
    for m, act in zip(health, cons):
        sensors = {}
        for name, st in m['sensors'].items():
            checks = list(st['checks'])
            if name in CONSISTENCY_CHECKS and 'no_data_yet' not in checks:
                checks = [c for c in checks if c not in CONSISTENCY_CHECKS[name]]
                checks = sorted(set(checks) | act[name])
                level = max([CHECK_LEVELS[c] for c in checks], default=OK)
                sensors[name] = {'level': LEVEL_NAMES[level], 'checks': checks}
            else:
                sensors[name] = st
        out.append({'stamp': m['stamp'], 'sensors': sensors})
    return out
