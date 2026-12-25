import json
import math

import numpy as np
import pytest

from ftl_bringup import evaluation as ev

SPAWN = (-2.0, -0.5, 0.0)


def _rows(t, poses, offset=0.0):
    """(N,5) bag rows: recv, stamp, x, y, yaw."""
    t = np.asarray(t, float)
    poses = np.asarray(poses, float)
    return np.column_stack([t, t + offset, poses])


def _active(origin, faults, t_values):
    out = []
    for t in t_values:
        act = [f for f in faults if f['start'] <= t <= (f['end'] if f['end'] is not None else 1e9)]
        out.append({'scenario': 'x', 'stamp': origin + t, 't': t, 'active': act})
    return out


def _fault(name, sensor, start, end, ftype='bias'):
    return {'name': name, 'sensor': sensor, 'type': ftype, 'field': None,
            'start': start, 'end': end}


# ------------------------------------------------------------ geometry
def test_yaw_from_quat():
    for yaw in (0.0, 0.5, -2.0, 3.0):
        assert ev.yaw_from_quat(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)) == \
            pytest.approx(yaw)


def test_world_to_map_reuses_frames():
    out = ev.poses_world_to_map([[-2.0, -0.5, 0.0], [-1.0, 0.5, 1.0]], SPAWN)
    assert out[0] == pytest.approx([0.0, 0.0, 0.0])
    assert out[1] == pytest.approx([1.0, 1.0, 1.0])


def test_interpolation_linear_and_yaw_wrap():
    t = [0.0, 1.0]
    poses = [[0.0, 0.0, 3.0], [1.0, 2.0, -3.0]]   # crosses +-pi
    out = ev.interpolate_poses(t, poses, [0.5], max_gap=2.0)
    assert out[0, 0] == pytest.approx(0.5)
    assert out[0, 1] == pytest.approx(1.0)
    assert abs(out[0, 2]) == pytest.approx(math.pi, abs=1e-6)


def test_interpolation_out_of_range_and_gap_are_nan():
    t = [0.0, 0.1, 5.0, 5.1]
    poses = np.zeros((4, 3))
    out = ev.interpolate_poses(t, poses, [-1.0, 0.05, 2.0, 5.05, 6.0], max_gap=0.2)
    assert np.isnan(out[0]).all() and np.isnan(out[2]).all() and np.isnan(out[4]).all()
    assert np.isfinite(out[1]).all() and np.isfinite(out[3]).all()


def test_associate_and_ate_constant_offset():
    gt_t = np.arange(0.0, 10.0, 0.02)
    gt = np.column_stack([gt_t, np.zeros_like(gt_t), np.zeros_like(gt_t)])
    est_t = np.arange(0.5, 9.5, 0.033)
    est = np.column_stack([est_t + 0.3, np.full_like(est_t, 0.4), np.full_like(est_t, 0.1)])
    t, e, g = ev.associate(est_t, est, gt_t, gt)
    assert len(t) == len(est_t)
    pos, yaw = ev.pose_errors(e, g)
    st = ev.error_stats(pos, yaw)
    assert st['ate_rmse'] == pytest.approx(0.5)
    assert st['mean'] == pytest.approx(0.5)
    assert st['max'] == pytest.approx(0.5)
    assert st['yaw_rmse'] == pytest.approx(0.1)


def test_error_stats_empty_is_nan():
    st = ev.error_stats([1.0, 2.0], [0.0, 0.0], np.array([False, False]))
    assert st['n'] == 0 and math.isnan(st['ate_rmse'])


def test_se2_alignment_recovers_transform():
    rng = np.random.default_rng(0)
    gt = np.column_stack([rng.uniform(-2, 2, 50), rng.uniform(-2, 2, 50), np.zeros(50)])
    est = ev.apply_se2(gt, -0.4, 1.0, -0.5)
    th, tx, ty = ev.align_se2(est, gt)
    back = ev.apply_se2(est, th, tx, ty)
    assert back[:, :2] == pytest.approx(gt[:, :2], abs=1e-9)


def test_consistent_mask_drops_foreign_sim_messages():
    recv = np.array([100.0, 100.1, 100.2])
    stamp = np.array([100.0, 3.0, 100.15])
    assert ev.consistent_mask(recv, stamp).tolist() == [True, False, True]


# ------------------------------------------------------------ faults
def test_fault_intervals_from_labels():
    faults = [_fault('a', 'imu', 20.0, 35.0), _fault('b', 'scan', 50.0, None, 'dropout')]
    msgs = _active(1000.0, faults, np.arange(0.0, 60.0, 0.2))
    iv = ev.fault_intervals(msgs, run_end=1100.0)
    assert [i['name'] for i in iv] == ['a', 'b']
    assert iv[0]['start'] == pytest.approx(1020.0) and iv[0]['end'] == pytest.approx(1035.0)
    assert iv[1]['end'] == 1100.0
    assert ev.fault_intervals(_active(0.0, faults, [5.0])) == []


def test_window_masks():
    iv = [{'start': 10.0, 'end': 20.0}]
    t = np.array([5.0, 15.0, 25.0, 60.0])
    in_f, post = ev.window_masks(t, iv, post_window=30.0)
    assert in_f.tolist() == [False, True, False, False]
    assert post.tolist() == [False, False, True, False]


def _health(t, **sensors):
    return {'stamp': t, 'sensors': {k: {'level': 'WARN' if v else 'OK', 'checks': v}
                                    for k, v in sensors.items()}}


def test_check_onsets_sees_new_check_within_same_level():
    msgs = [_health(0.0, imu=['no_data_yet']), _health(1.0, imu=[]),
            _health(2.0, imu=['high_latency']), _health(3.0, imu=['high_latency', 'spikes']),
            _health(4.0, imu=['high_latency', 'spikes'])]
    assert ev.check_onsets(msgs) == [(2.0, 'imu', 'high_latency'), (3.0, 'imu', 'spikes')]


def test_detection_delay_miss_and_any_sensor():
    iv = [{'name': 'bias', 'sensor': 'imu', 'type': 'bias', 'start': 100.0, 'end': 110.0,
           't_start': 20.0, 't_end': 30.0},
          {'name': 'slip', 'sensor': 'odom', 'type': 'scale', 'start': 200.0, 'end': 210.0,
           't_start': 120.0, 't_end': 130.0}]
    onsets = [(99.0, 'imu', 'spikes'),            # before the fault -> ignored
              (100.6, 'system', 'yaw_rate_unattributed'),
              (101.5, 'imu', 'yaw_rate_vote'),
              (220.0, 'odom', 'frozen')]          # after end + grace -> miss
    events = [{'stamp': 101.5, 'sensor': 'imu', 'from': 'OK', 'to': 'ERROR', 'checks': []}]
    rows = ev.detect(iv, onsets, ev.event_flags(events), grace=5.0)
    assert rows[0]['detected'] and rows[0]['delay'] == pytest.approx(1.5)
    assert rows[0]['check'] == 'yaw_rate_vote'
    assert rows[0]['delay_event'] == pytest.approx(1.5)
    assert rows[0]['delay_any'] == pytest.approx(0.6)
    assert not rows[1]['detected'] and math.isnan(rows[1]['delay'])


def test_detection_in_grace_period():
    iv = [{'name': 'f', 'sensor': 'odom', 'type': 'x', 'start': 0.0, 'end': 5.0,
           't_start': 0.0, 't_end': 5.0}]
    rows = ev.detect(iv, [(8.0, 'odom', 'timeout')], grace=5.0)
    assert rows[0]['detected'] and not rows[0]['detected_in_fault']


def test_event_flags_only_raises():
    evs = [{'stamp': 1.0, 'sensor': 'odom', 'from': None, 'to': 'STALE', 'checks': []},
           {'stamp': 2.0, 'sensor': 'odom', 'from': 'STALE', 'to': 'WARN', 'checks': ['low_rate']},
           {'stamp': 3.0, 'sensor': 'odom', 'from': 'ERROR', 'to': 'WARN', 'checks': []},
           {'stamp': 4.0, 'sensor': 'odom', 'from': 'WARN', 'to': 'ERROR', 'checks': ['timeout']}]
    assert [e[0] for e in ev.event_flags(evs)] == [2.0, 4.0]


def test_false_positives():
    iv = [{'sensor': 'imu', 'start': 100.0, 'end': 110.0}]
    onsets = [(2.0, 'odom', 'low_rate'),     # warm-up -> ignored
              (50.0, 'odom', 'spikes'),       # FP
              (105.0, 'imu', 'frozen'),       # inside fault on imu -> not FP
              (113.0, 'imu', 'spikes'),       # within grace -> not FP
              (105.0, 'odom', 'yaw_rate_vote'),  # imu fault but odom flagged -> FP
              (130.0, 'system', 'cmd_tracking')]  # not a sensor -> ignored
    n, rate, fps = ev.false_positives(onsets, iv, t_begin=5.0, t_end=125.0, grace=5.0)
    assert n == 2
    assert rate == pytest.approx(1.0)
    assert {f[1] for f in fps} == {'odom'}


# ---------------------------------------------------------- task success
WPS = [(1.0, 0.0), (1.0, 1.0), (0.0, 0.0)]


def _path(points, n=20):
    seg = []
    for a, b in zip(points[:-1], points[1:]):
        for k in range(n):
            s = k / n
            seg.append((a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]), 0.0))
    seg.append((points[-1][0], points[-1][1], 0.0))
    return np.asarray(seg)


def test_route_progress_two_laps():
    path = _path([(0, 0), (1, 0), (1, 1), (0, 0), (1, 0), (1, 1), (0, 0)])
    t = np.arange(len(path), dtype=float)
    r = ev.route_progress(t, path, WPS, laps=2)
    assert r['success'] and r['laps_completed'] == 2 and r['waypoints_reached'] == 6


def test_route_progress_requires_order_and_tolerance():
    # starts at the last waypoint (spawn) but never visits (1, 1)
    path = _path([(0, 0), (1, 0), (0.5, 0.5), (0, 0)])
    r = ev.route_progress(np.arange(len(path), dtype=float), path, WPS, laps=2)
    assert not r['success'] and r['waypoints_reached'] == 1 and r['laps_completed'] == 0


def test_route_from_yaml_converts_world():
    route = {'frame_id': 'world', 'laps': 2, 'waypoints': [{'x': -1.0, 'y': -0.5}]}
    wps, laps = ev.route_from_yaml(route, SPAWN)
    assert laps == 2 and wps[0][:2] == pytest.approx((1.0, 0.0))


def test_scenario_from_name():
    assert ev.scenario_from_name('imu_gyro_bias_20261207_005013') == 'imu_gyro_bias'
    assert ev.scenario_from_name('scan_dropout_run03') == 'scan_dropout'
    assert ev.scenario_from_name('weird') == 'weird'


def test_mean_std_ignores_nan():
    m, s, n = ev.mean_std([1.0, 3.0, math.nan])
    assert (m, n) == (2.0, 2) and s == pytest.approx(math.sqrt(2.0))


# -------------------------------------------------------------- full run
def test_evaluate_run_end_to_end():
    origin = 1000.0
    t = origin + np.arange(0.0, 60.0, 0.02)
    # ground truth in world: straight line along +x from the spawn pose
    gt_world = np.column_stack([-2.0 + 0.05 * (t - origin), np.full_like(t, -0.5),
                                np.zeros_like(t)])
    gt_rows = _rows(t, gt_world)
    # plus messages from a foreign simulator instance with a different clock
    foreign = _rows(t[:100], np.full((100, 3), 9.0))
    foreign[:, 1] -= 500.0
    gt_rows = np.vstack([gt_rows, foreign])
    est_map = np.column_stack([0.05 * (t - origin), np.zeros_like(t), np.zeros_like(t)])
    wheel_map = est_map.copy()
    in_fault = (t >= origin + 20) & (t <= origin + 30)
    wheel_map[in_fault, 1] += 0.2
    faults = [_fault('slip', 'odom', 20.0, 30.0, 'scale')]
    active = _active(origin, faults, np.arange(0.0, 60.0, 0.2))
    health = [_health(origin + s, odom=(['linear_velocity_vs_cmd'] if 20.5 <= s <= 31 else []),
                      imu=(['spikes'] if 45 <= s <= 46 else []))
              for s in np.arange(0.0, 60.0, 0.05)]
    data = {'gt': gt_rows, 'odom': _rows(t[::3], est_map[::3]),
            'wheel': _rows(t[::3], wheel_map[::3]), 'amcl': _rows(t[::50], est_map[::50])}
    wps = [(1.0, 0.0, 0.0), (2.5, 0.0, 0.0)]
    row, det, series = ev.evaluate_run(
        data, SPAWN, wps, 1, None, active_msgs=active, health_msgs=health,
        event_msgs=[json.loads(json.dumps({'stamp': origin + 20.5, 'sensor': 'odom',
                                           'from': 'OK', 'to': 'ERROR', 'checks': []}))])
    assert row['foreign_msg_frac'] == pytest.approx(100 / len(gt_rows))
    assert row['odom_ate_rmse'] == pytest.approx(0.0, abs=1e-9)
    assert row['wheel_fault_ate_rmse'] == pytest.approx(0.2)
    assert row['wheel_post_max'] == pytest.approx(0.0, abs=1e-9)
    assert det[0]['detected'] and det[0]['delay'] == pytest.approx(0.5, abs=0.06)
    assert row['fp_count'] == 1 and row['fp_checks'] == 'imu/spikes'
    assert row['success'] and row['success_source'] == 'ground_truth'
    row2, _, _ = ev.evaluate_run(data, SPAWN, wps, 1, {'success': False, 'laps_completed': 0},
                                 active_msgs=active)
    assert row2['success'] is False and row2['success_gt'] is True


# ------------------------------------------------ health_eval / fp_time_bounds
def _hmsgs(stamps_checks):
    return [{'stamp': t, 'sensors': {'imu': {'level': 'OK', 'checks': c},
                                     'odom': {'level': 'OK', 'checks': []}}}
            for t, c in stamps_checks]


def test_fp_time_bounds():
    h = _hmsgs([(1.0, []), (2.0, []), (50.0, [])])
    assert ev.fp_time_bounds(h, 0.5, warmup=5.0) == (6.0, 50.0)
    assert ev.fp_time_bounds(h, 3.0, warmup=5.0) == (8.0, 50.0)


def test_health_eval_detection_and_fp():
    iv = [{'name': 'gyro', 'sensor': 'imu', 'type': 'bias', 'start': 20.0, 'end': 30.0,
           't_start': 20.0, 't_end': 30.0}]
    h = _hmsgs([(10.0, []), (12.0, ['spikes']), (13.0, []), (21.5, ['yaw_rate_vote']),
                 (40.0, [])])
    det, n_fp, fp_rate, fp_list = ev.health_eval(h, iv, 6.0, 66.0)
    assert det[0]['detected'] and det[0]['delay'] == pytest.approx(1.5)
    assert det[0]['check'] == 'yaw_rate_vote'
    assert n_fp == 1 and fp_list == [(12.0, 'imu', 'spikes')]
    assert fp_rate == pytest.approx(1.0)
