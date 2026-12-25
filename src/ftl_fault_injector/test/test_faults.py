import glob
import math
import os
import random

import pytest

from ftl_fault_injector.faults import FaultSpec, Scenario

HERE = os.path.dirname(os.path.abspath(__file__))
SCENARIOS = os.path.join(HERE, '..', '..', 'ftl_bringup', 'config', 'scenarios')


def test_activity_window():
    f = FaultSpec({'sensor': 'imu', 'type': 'bias', 'start': 10, 'duration': 5, 'value': 0.1})
    assert not f.is_active(9.99)
    assert f.is_active(10.0)
    assert f.is_active(14.99)
    assert not f.is_active(15.0)


def test_open_ended_fault():
    f = FaultSpec({'sensor': 'odom', 'type': 'dropout', 'start': 3})
    assert math.isinf(f.end)
    assert f.is_active(1e6)
    assert f.to_dict()['end'] is None


def test_field_ops():
    rng = random.Random(0)
    drift = FaultSpec({'sensor': 'imu', 'type': 'drift', 'start': 10, 'rate': 0.01})
    assert drift.field_value(1.0, 20.0, rng) == pytest.approx(1.1)
    scale = FaultSpec({'sensor': 'odom', 'type': 'scale', 'factor': 1.5})
    assert scale.field_value(0.2, 0.0, rng) == pytest.approx(0.3)
    bias = FaultSpec({'sensor': 'imu', 'type': 'bias', 'value': -0.2})
    assert bias.field_value(0.0, 0.0, rng) == pytest.approx(-0.2)


def test_spike_probability():
    rng = random.Random(1)
    f = FaultSpec({'sensor': 'imu', 'type': 'spike', 'probability': 0.1, 'magnitude': 2.0})
    out = [f.field_value(0.0, 0.0, rng) for _ in range(5000)]
    frac = sum(1 for v in out if v != 0.0) / len(out)
    assert 0.08 < frac < 0.12
    assert all(v in (0.0, 2.0, -2.0) for v in out)


@pytest.mark.parametrize('raw', [
    {'sensor': 'gps', 'type': 'bias'},
    {'sensor': 'imu', 'type': 'explode'},
    {'sensor': 'odom', 'type': 'bias', 'field': 'angular_velocity_z'},
    {'sensor': 'imu', 'type': 'bias', 'duration': 0},
])
def test_invalid(raw):
    with pytest.raises(ValueError):
        FaultSpec(raw)


def test_duplicate_names():
    with pytest.raises(ValueError):
        Scenario.from_dict({'faults': [
            {'name': 'a', 'sensor': 'imu', 'type': 'dropout'},
            {'name': 'a', 'sensor': 'odom', 'type': 'dropout'}]})


@pytest.mark.parametrize('path', sorted(glob.glob(os.path.join(SCENARIOS, '*.yaml'))))
def test_shipped_scenarios_load(path):
    sc = Scenario.from_file(path)
    assert sc.name
    if os.path.basename(path) != 'nominal.yaml':
        assert sc.faults
