import math
import random

import pytest

from ftl_adaptive_fusion.transforms2d import (MapOdomKeeper, compose, inverse, map_to_odom,
                                              quaternion_from_yaw, wrap, yaw_from_quaternion)


def _close(a, b):
    assert a[0] == pytest.approx(b[0], abs=1e-9)
    assert a[1] == pytest.approx(b[1], abs=1e-9)
    assert wrap(a[2] - b[2]) == pytest.approx(0.0, abs=1e-9)


def test_inverse_and_compose():
    rng = random.Random(1)
    for _ in range(50):
        t = (rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(-math.pi, math.pi))
        _close(compose(t, inverse(t)), (0.0, 0.0, 0.0))
        _close(compose(inverse(t), t), (0.0, 0.0, 0.0))


def test_compose_known_value():
    _close(compose((1.0, 0.0, math.pi / 2), (1.0, 0.0, 0.0)), (1.0, 1.0, math.pi / 2))


def test_map_to_odom_recovers_correction():
    rng = random.Random(2)
    for _ in range(50):
        map_T_odom = (rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-0.5, 0.5))
        odom_T_base = (rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(-math.pi, math.pi))
        map_T_base = compose(map_T_odom, odom_T_base)
        _close(map_to_odom(map_T_base, odom_T_base), map_T_odom)


def test_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.1):
        assert yaw_from_quaternion(*quaternion_from_yaw(yaw)) == pytest.approx(yaw)


def test_keeper_holds_while_scan_unhealthy():
    k = MapOdomKeeper()
    assert k.map_T_odom is None and k.correction_age(1.0) is None
    # first pose is always accepted, even when holding (nothing to keep yet)
    assert k.update((1.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0, hold=True)
    assert k.update((2.0, 0.0, 0.0), (1.0, 0.0, 0.0), 2.0)
    _close(k.map_T_odom, (1.0, 0.0, 0.0))
    assert not k.update((5.0, 0.0, 0.0), (1.0, 0.0, 0.0), 3.0, hold=True)
    _close(k.map_T_odom, (1.0, 0.0, 0.0))
    assert k.correction_age(4.0) == pytest.approx(2.0)
    assert k.updates == 2 and k.ignored == 1
