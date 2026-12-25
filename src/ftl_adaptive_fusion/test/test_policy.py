import pytest

from ftl_adaptive_fusion.policy import (DROP, IMU_GYRO_COV_INDEX, INFLATE, ODOM_TWIST_COV_INDEX,
                                        PASS, SENSOR_CHANNELS, SensorPolicy, apply_covariance,
                                        channel_levels, drop_message, effective_level)

ODOM = SENSOR_CHANNELS['odom']


def test_effective_level_ignores_checks():
    assert effective_level('OK', []) == 'OK'
    assert effective_level('STALE', ['no_data_yet']) == 'OK'
    assert effective_level('WARN', ['low_rate']) == 'WARN'
    assert effective_level('WARN', ['low_rate'], ignore_checks=('low_rate',)) == 'OK'
    assert effective_level('ERROR', ['timeout', 'low_rate'], ignore_checks=('low_rate',)) == 'ERROR'
    assert effective_level('ERROR', ['yaw_rate_vote', 'high_latency'],
                           ignore_checks=('yaw_rate_vote',)) == 'WARN'
    assert effective_level('ERROR', []) == 'ERROR'      # no reason given: trust the level


def test_channel_levels_route_checks_to_channels():
    assert channel_levels('ERROR', ['yaw_rate_vote'], ODOM) == {'linear': 'OK', 'angular': 'ERROR'}
    assert channel_levels('ERROR', ['linear_velocity_vs_cmd'], ODOM) == \
        {'linear': 'ERROR', 'angular': 'OK'}
    assert channel_levels('ERROR', ['frozen'], ODOM) == {'linear': 'ERROR', 'angular': 'ERROR'}
    assert channel_levels('ERROR', ['yaw_rate_vote', 'spikes'], ODOM) == \
        {'linear': 'WARN', 'angular': 'ERROR'}
    assert channel_levels('WARN', ['low_rate'], ODOM, ignore_checks=('low_rate',)) == \
        {'linear': 'OK', 'angular': 'OK'}
    assert channel_levels('OK', [], ('angular',)) == {'angular': 'OK'}


def test_policy_actions_and_probation():
    p = SensorPolicy(('angular',), probation_time=2.0)
    assert p.update('OK', [], 0.0) == {'angular': PASS}
    assert p.update('WARN', ['spikes'], 1.0) == {'angular': INFLATE}
    assert p.update('ERROR', ['frozen'], 2.0) == {'angular': DROP}
    assert p.update('ERROR', ['frozen'], 3.0) == {'angular': DROP}
    # recovered, but still on probation for 2 s after the last ERROR (t=3)
    assert p.update('OK', [], 3.5) == {'angular': INFLATE}
    assert p.update('OK', [], 4.9) == {'angular': INFLATE}
    assert p.update('OK', [], 5.0) == {'angular': PASS}
    assert p.reset() == {'angular': PASS}


def test_policy_partial_drop_keeps_message():
    p = SensorPolicy(ODOM)
    acts = p.update('ERROR', ['yaw_rate_vote'], 0.0)
    assert acts == {'linear': PASS, 'angular': DROP}
    assert not drop_message(acts)
    acts = p.update('ERROR', ['timeout'], 1.0)
    assert drop_message(acts)
    assert not drop_message({})


def test_apply_covariance_odom_and_imu():
    cov = [0.0] * 36
    cov[0] = cov[7] = 4e-4
    cov[35] = 9e-4
    out = apply_covariance(cov, {'linear': INFLATE, 'angular': DROP},
                           ODOM_TWIST_COV_INDEX, 10.0, 1e3)
    assert out[0] == pytest.approx(4e-3) and out[7] == pytest.approx(4e-3)
    assert out[35] == 1e3
    assert cov[0] == 4e-4                                  # input not modified
    gyro = [1e-4, 0, 0, 0, 1e-4, 0, 0, 0, 1e-4]
    out = apply_covariance(gyro, {'angular': INFLATE}, IMU_GYRO_COV_INDEX, 100.0, 1e3)
    assert out[8] == pytest.approx(1e-2) and out[1] == 0
    assert apply_covariance(gyro, {'angular': PASS}, IMU_GYRO_COV_INDEX, 100.0, 1e3) == gyro


# ---------------------------------------------------------------- v2 options
from ftl_adaptive_fusion.policy import SUBSTITUTE, input_lost, substitute_speed  # noqa: E402


def test_v1_default_has_no_substitution():
    p = SensorPolicy(ODOM)
    acts = p.update('ERROR', ['linear_velocity_vs_cmd', 'yaw_rate_vote'], 0.0)
    assert acts == {'linear': DROP, 'angular': DROP} and drop_message(acts)


def test_substitute_linear_channel_never_drops_message():
    p = SensorPolicy(ODOM, probation_time=2.0, substitute_channels=('linear',))
    acts = p.update('ERROR', ['linear_velocity_vs_cmd'], 0.0)
    assert acts == {'linear': SUBSTITUTE, 'angular': PASS}
    acts = p.update('ERROR', ['linear_velocity_vs_cmd', 'yaw_rate_vote'], 1.0)
    assert acts == {'linear': SUBSTITUTE, 'angular': DROP}
    assert not drop_message(acts)
    # probation after the fault still inflates (not substitutes)
    assert p.update('OK', [], 2.0) == {'linear': INFLATE, 'angular': INFLATE}
    assert p.update('OK', [], 3.1) == {'linear': PASS, 'angular': PASS}
    # WARN is still inflate
    assert p.update('WARN', ['spikes'], 4.0) == {'linear': INFLATE, 'angular': INFLATE}


def test_timeout_ignored_passes_arriving_data():
    # v2 gate ignores 'timeout': data that arrives is not wrong, just was missing
    p = SensorPolicy(ODOM, ignore_checks=('low_rate', 'timeout'),
                     substitute_channels=('linear',))
    assert p.update('ERROR', ['timeout'], 0.0) == {'linear': PASS, 'angular': PASS}
    assert p.update('ERROR', ['low_rate', 'timeout'], 1.0) == {'linear': PASS, 'angular': PASS}
    assert p.update('ERROR', ['frozen', 'timeout'], 2.0) == {'linear': SUBSTITUTE, 'angular': DROP}


def test_apply_covariance_substitute():
    cov = [0.0] * 36
    cov[0] = cov[7] = 4e-4
    cov[35] = 9e-4
    out = apply_covariance(cov, {'linear': SUBSTITUTE, 'angular': DROP},
                           ODOM_TWIST_COV_INDEX, 10.0, 1e3, substitute_variance=2.5e-3)
    assert out[0] == out[7] == 2.5e-3 and out[35] == 1e3
    with pytest.raises(ValueError):
        apply_covariance(cov, {'linear': SUBSTITUTE}, ODOM_TWIST_COV_INDEX, 10.0, 1e3)


def test_substitute_speed_bounds():
    assert substitute_speed(0.3, 0.05) == 0.3
    assert substitute_speed(-0.2, 0.05) == -0.2
    assert substitute_speed(2.0, 0.0, max_speed=0.5) == 0.5
    assert substitute_speed(-2.0, 0.0, max_speed=0.5) == -0.5
    assert substitute_speed(0.3, 0.6, cmd_timeout=0.5) == 0.0      # controller idle
    assert substitute_speed(None, None) == 0.0
    assert substitute_speed(0.3, -0.1) == 0.0                       # clock jumped back


def test_input_lost():
    assert not input_lost(None, 5.0, 0.1)          # never received: nothing to substitute
    assert not input_lost(4.95, 5.0, 0.1)
    assert input_lost(4.85, 5.0, 0.1)
