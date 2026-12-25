import ast
import math
import os

import pytest

from ftl_health_monitor import monitor_core as mc

NODE = os.path.join(os.path.dirname(__file__), '..', 'ftl_health_monitor',
                    'health_monitor_node.py')


# ------------------------------------------------ drift guard against the node
def _node_ast():
    with open(NODE) as f:
        return ast.parse(f.read())


def _strip_doc(fn):
    body = fn.body
    if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
        body = body[1:]
    return [ast.dump(s) for s in body]


def test_sensor_state_identical_to_node():
    node_cls = next(n for n in _node_ast().body
                    if isinstance(n, ast.ClassDef) and n.name == 'SensorState')
    with open(mc.__file__) as f:
        core_cls = next(n for n in ast.parse(f.read()).body
                        if isinstance(n, ast.ClassDef) and n.name == 'SensorState')
    node_m = {f.name: _strip_doc(f) for f in node_cls.body if isinstance(f, ast.FunctionDef)}
    core_m = {f.name: _strip_doc(f) for f in core_cls.body if isinstance(f, ast.FunctionDef)}
    assert node_m == core_m


def test_defaults_and_levels_match_node():
    tree = _node_ast()
    declared = {}
    for n in ast.walk(tree):
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'dp'
                and len(n.args) == 2 and isinstance(n.args[0], ast.Constant)
                and isinstance(n.args[1], ast.Constant)):
            declared[n.args[0].value] = n.args[1].value
    for k, v in declared.items():
        if k in mc.DEFAULTS:
            assert mc.DEFAULTS[k] == v, k
    sensors = next(n for n in tree.body if isinstance(n, ast.Assign)
                   and n.targets[0].id == 'SENSORS')
    for key, val in zip(sensors.value.keys, sensors.value.values):
        name = key.value
        _, _, rate, timeout, frozen = [ast.literal_eval(e) if not isinstance(e, ast.Name)
                                       else None for e in val.elts]
        assert mc.DEFAULTS[f'{name}.expected_rate'] == rate
        assert mc.DEFAULTS[f'{name}.timeout'] == timeout
        assert mc.DEFAULTS[f'{name}.frozen_count'] == frozen
    levels = next(n for n in tree.body if isinstance(n, ast.Assign)
                  and n.targets[0].id == 'CHECK_LEVELS')
    names = {k.value: v.id for k, v in zip(levels.value.keys, levels.value.values)}
    lv = {'OK': mc.OK, 'WARN': mc.WARN, 'ERROR': mc.ERROR}
    assert {k: lv[v] for k, v in names.items()} == mc.CHECK_LEVELS


# ------------------------------------------------------------------ params
def test_flatten_params():
    doc = {'health_monitor': {'ros__parameters': {
        'yaw_rate_threshold': 0.05, 'imu': {'timeout': 0.2},
        'spike_floor': {'odom_linear_x': 0.1}}}}
    p = mc.params_from_yaml_dict(doc)
    assert p['yaw_rate_threshold'] == 0.05
    assert p['imu.timeout'] == 0.2
    assert p['spike_floor.odom_linear_x'] == 0.1
    assert p['odom.timeout'] == mc.DEFAULTS['odom.timeout']


# ------------------------------------------------------------------ replay
def _nominal_streams(t_end=10.0, imu_bias=lambda t: 0.0, odom_scale=1.0):
    """Robot turning at 0.3 rad/s, driving 0.2 m/s, perfectly following cmd."""
    odom, imu, scan, fused, cmd = [], [], [], [], []
    for k in range(int(t_end * 50)):
        t = k * 0.02
        odom.append((t, t, 0.2 * odom_scale + 1e-4 * (k % 3), 0.3 + 1e-4 * (k % 5)))
        fused.append((t + 0.001, t))
    for k in range(int(t_end * 100)):
        t = k * 0.01
        imu.append((t, t, 1e-4 * (k % 7), 0.0, 0.3 + imu_bias(t) + 1e-4 * (k % 4),
                    0.0, 0.0, 9.81 + 1e-3 * (k % 3)))
    for k in range(int(t_end * 5)):
        t = k * 0.2
        scan.append((t, t, float(k)))
    for k in range(int(t_end * 20)):
        t = k * 0.05 + 0.003
        cmd.append((t, 0.2, 0.3))
    return {'odom': odom, 'imu': imu, 'scan': scan, 'fused': fused, 'cmd': cmd}


def _ticks(t_end):
    return [k * 0.05 for k in range(1, int(t_end * 20))]


def _active(health, sensor, check, after=2.0):
    return [m['stamp'] for m in health if m['stamp'] > after
            and check in m['sensors'][sensor]['checks']]


def test_replay_nominal_is_clean():
    health = mc.replay(_nominal_streams(), _ticks(10.0))
    for m in health:
        if m['stamp'] < 4.0:      # rate window filling + 2 s clear time
            continue
        for s in ('odom', 'imu', 'scan', 'fused', 'system'):
            assert m['sensors'][s]['checks'] == [], (m['stamp'], s, m['sensors'][s])


def test_replay_detects_gyro_bias_with_vote():
    streams = _nominal_streams(imu_bias=lambda t: 0.2 if t >= 5.0 else 0.0)
    health = mc.replay(streams, _ticks(10.0))
    hits = _active(health, 'imu', 'yaw_rate_vote')
    assert hits and 5.0 < hits[0] < 6.5
    assert not _active(health, 'odom', 'yaw_rate_vote')


def test_replay_detects_slip():
    health = mc.replay(_nominal_streams(odom_scale=1.5), _ticks(6.0))
    assert _active(health, 'odom', 'linear_velocity_vs_cmd')


def test_replay_messages_at_tick_time_processed_after_the_tick():
    streams = {'odom': [(1.0, 1.0, 0.0, 0.0)]}
    health = mc.replay(streams, [1.0, 1.05], {'odom.timeout': 10.0})
    assert health[0]['sensors']['odom']['checks'] == ['no_data_yet']
    assert health[1]['sensors']['odom']['level'] != 'STALE'


def test_fast_path_matches_full_replay():
    streams = _nominal_streams(t_end=12.0, imu_bias=lambda t: 0.02 * max(t - 4.0, 0.0),
                               odom_scale=1.0)
    p = dict(mc.DEFAULTS)
    health, trace = mc.replay(streams, _ticks(12.0), p, with_trace=True)
    cons = mc.consistency_checks(trace, p)
    for m, act in zip(health, cons):
        for s, cs in mc.CONSISTENCY_CHECKS.items():
            assert set(m['sensors'][s]['checks']) & set(cs) == act[s]
    # re-thresholding through the fast path == a full replay with those thresholds
    p2 = dict(p, yaw_rate_threshold=0.03, yaw_rate_rel_threshold=0.0)
    full = mc.replay(streams, _ticks(12.0), p2)
    sub = mc.substitute_consistency(health, mc.consistency_checks(trace, p2))
    assert [m['sensors'] for m in sub] == [
        {k: {'level': v['level'], 'checks': v['checks']} for k, v in m['sensors'].items()}
        for m in full]


# ------------------------------------------------------------------ margins
def test_consistency_scores():
    trace = [{'odom_wz': 0.3, 'imu_wz': 0.5, 'cmd_wz': 0.3, 'odom_vx': 0.3, 'cmd_vx': 0.2,
              'stamp': 0.0},
             {'odom_wz': None, 'imu_wz': 0.5, 'cmd_wz': 0.3, 'odom_vx': None, 'cmd_vx': 0.2,
              'stamp': 0.05}]
    sc = mc.consistency_scores(trace, dict(mc.DEFAULTS, yaw_rate_rel_threshold=0.0,
                                           linear_rel_threshold=0.5))
    assert sc['imu_yaw'][0] == pytest.approx(0.2)
    assert sc['odom_yaw'][0] == pytest.approx(0.0)
    assert sc['slip'][0] == pytest.approx(0.1 - 0.1)
    assert math.isnan(sc['imu_yaw'][1]) and math.isnan(sc['slip'][1])


def test_sustained_max():
    t = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]
    x = [0.0, 1.0, 1.0, 1.0, 0.2, 5.0, 0.0, 0.0]
    assert mc.sustained_max(t, x, 2.0) == pytest.approx(1.0)   # 1..3 above 1.0
    assert mc.sustained_max(t, x, 0.0) == pytest.approx(5.0)
    assert mc.sustained_max(t, x, 3.0) == pytest.approx(0.2)   # 1..4
    assert mc.sustained_max(t, x, 100.0) == -math.inf
    x_nan = [0.0, 1.0, math.nan, 1.0, 1.0, 1.0, 0.0, 0.0]
    assert mc.sustained_max(t, x_nan, 2.0) == pytest.approx(1.0)  # 3..5
    mask = [True] * 8
    mask[4] = False
    assert mc.sustained_max(t, x_nan, 2.0, mask) == pytest.approx(0.0)


def test_sustained_max_agrees_with_debounce():
    import random
    rng = random.Random(1)
    t = [k * 0.05 for k in range(400)]
    x = [rng.random() for _ in t]
    level = mc.sustained_max(t, x, 0.5)
    for thr, expect in ((level - 1e-9, True), (level + 1e-9, False)):
        d = mc.Debounce(0.5, 2.0)
        raised = any(d.update(v > thr, tt) for tt, v in zip(t, x))
        assert raised == expect


# ------------------------------------------------------------------ stalls
def test_recorder_stalls_and_repair():
    stalls = mc.recorder_stalls([1.0, 1.05, 1.10, 1.15], [1.001, 1.20, 1.20, 1.151])
    assert stalls == [(1.05, 1.20)]
    # 0.3 s delayed stream (delay fault): offset preserved; burst at 1.20 repaired
    rows = [(t + 0.3, t, 0.0) for t in (0.5, 0.6, 0.7, 0.8)] + \
           [(1.20, 0.80, 1.0), (1.20, 0.85, 2.0)]
    out = mc.repair_stalls(rows, stalls)
    assert [round(r[0], 6) for r in out][-2:] == [1.10, 1.15]
    assert out[0][0] == pytest.approx(0.8)
    assert mc.repair_stalls(rows, []) == [list(map(float, r)) for r in rows]
