from ftl_adaptive_fusion.state_machine import (CRITICAL, DEGRADED, NORMAL, RECOVERING,
                                               SEV_CRITICAL, SEV_DEGRADED, SEV_OK,
                                               ConditionTimer, StateMachine, assess)


def test_assess_ok_and_degraded():
    assert assess({}) == (SEV_OK, [])
    assert assess({'odom': 'OK', 'imu': 'OK', 'scan': 'OK'}) == (SEV_OK, [])
    assert assess({'imu': 'ERROR'}) == (SEV_DEGRADED, ['imu_error'])
    assert assess({'scan': 'ERROR'}, scan_error_duration=5.0) == (SEV_DEGRADED, ['scan_error'])
    assert assess({'system': 'WARN'}) == (SEV_DEGRADED, ['system_warn'])
    assert assess({'system': 'WARN'}, degrade_on_warn=('odom',)) == (SEV_OK, [])


def test_assess_critical_rules():
    sev, why = assess({'odom': 'ERROR', 'imu': 'ERROR'})
    assert sev == SEV_CRITICAL and 'no_odometry_source' in why
    sev, why = assess({'scan': 'ERROR', 'imu': 'ERROR'})
    assert sev == SEV_CRITICAL and 'dead_reckoning_on_faulty_sensor' in why
    sev, why = assess({'scan': 'ERROR'}, scan_error_duration=20.0, max_dead_reckoning_time=15.0)
    assert sev == SEV_CRITICAL and why[0] == 'dead_reckoning_too_long'
    sev, why = assess({'fused': 'ERROR'})
    assert sev == SEV_CRITICAL and why[0] == 'fused_output_lost'
    assert assess({}, health_stale=True)[0] == SEV_CRITICAL


def test_state_machine_hysteresis():
    sm = StateMachine(recovering_hold=3.0)
    assert sm.update(SEV_OK, 0.0) == (NORMAL, False)
    assert sm.update(SEV_DEGRADED, 1.0) == (DEGRADED, True)
    assert sm.update(SEV_CRITICAL, 2.0) == (CRITICAL, True)
    assert sm.update(SEV_DEGRADED, 3.0) == (DEGRADED, True)
    assert sm.update(SEV_OK, 4.0) == (RECOVERING, True)
    assert sm.since == 4.0
    assert sm.update(SEV_OK, 6.9) == (RECOVERING, False)
    # relapse during RECOVERING restarts the hold
    assert sm.update(SEV_DEGRADED, 7.0) == (DEGRADED, True)
    assert sm.update(SEV_OK, 7.5) == (RECOVERING, True)
    assert sm.update(SEV_OK, 10.0) == (RECOVERING, False)
    assert sm.update(SEV_OK, 10.5) == (NORMAL, True)
    assert sm.update(SEV_OK, 11.0) == (NORMAL, False)


def test_critical_to_recovering_directly():
    sm = StateMachine(recovering_hold=1.0)
    sm.update(SEV_CRITICAL, 0.0)
    assert sm.update(SEV_OK, 1.0) == (RECOVERING, True)
    assert sm.update(SEV_CRITICAL, 1.5) == (CRITICAL, True)


def test_condition_timer():
    c = ConditionTimer()
    assert c.update(False, 0.0) == 0.0
    assert c.update(True, 1.0) == 0.0
    assert c.update(True, 4.0) == 3.0
    assert c.update(False, 5.0) == 0.0
    assert c.update(True, 6.0) == 0.0
