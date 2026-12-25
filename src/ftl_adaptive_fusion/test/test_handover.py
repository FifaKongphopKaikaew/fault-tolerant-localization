import math

import pytest

from ftl_adaptive_fusion.handover import ReinitTrigger, held_pose, initial_pose_covariance
from ftl_adaptive_fusion.transforms2d import compose, map_to_odom


def test_held_pose_is_inverse_of_map_to_odom():
    map_T_base = (1.0, 2.0, 0.3)
    odom_T_base = (-0.5, 0.7, -1.2)
    m2o = map_to_odom(map_T_base, odom_T_base)
    out = held_pose(m2o, odom_T_base)
    assert out == pytest.approx(map_T_base)
    # robot moves 1 m forward in odom -> 1 m forward in map
    moved = compose(odom_T_base, (1.0, 0.0, 0.0))
    exp = compose(map_T_base, (1.0, 0.0, 0.0))
    assert held_pose(m2o, moved) == pytest.approx(exp)


def test_reinit_when_scan_returns_after_gap():
    r = ReinitTrigger(scan_gap=1.0)
    t = 0.0
    while t < 20.0:                      # nominal 5 Hz scans, no hold
        assert not r.on_scan(t)
        t += 0.2
    assert not r.on_hold(True, 20.6)    # LiDAR ERROR (last scan at ~19.8)
    assert not r.on_hold(True, 25.0)
    assert r.on_scan(30.0)              # first scan after a 10 s gap -> reinit
    assert not r.on_scan(30.2)          # only once per outage
    assert not r.on_hold(False, 32.0)   # release: already done
    assert r.reinits == 1


def test_reinit_on_release_without_gap():
    r = ReinitTrigger(scan_gap=1.0)
    for i in range(50):
        r.on_scan(i * 0.2)
    assert not r.on_hold(True, 10.0)    # ERROR while scans keep coming (e.g. frozen)
    for i in range(10):
        assert not r.on_scan(10.0 + i * 0.2)
    assert r.on_hold(False, 12.0)       # hold ends -> reinit from held estimate
    assert not r.on_hold(False, 12.1)
    assert r.reinits == 1


def test_no_reinit_without_hold():
    r = ReinitTrigger(scan_gap=1.0)
    assert not r.on_scan(0.0)
    assert not r.on_scan(5.0)           # gap but no hold (e.g. start-up)
    assert not r.on_hold(False, 6.0)
    # second outage after a first one
    r.on_hold(True, 10.0)
    assert r.on_scan(15.0)
    r.on_hold(False, 16.0)
    r.on_hold(True, 20.0)
    assert r.on_scan(25.0)
    assert r.reinits == 2


def test_initial_pose_covariance():
    cov = initial_pose_covariance(0.01, 0.005)
    assert len(cov) == 36 and cov[0] == cov[7] == 0.01 and cov[35] == 0.005
    assert sum(cov) == pytest.approx(0.025)
    assert not math.isnan(sum(cov))
