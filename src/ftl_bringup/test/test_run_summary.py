from ftl_bringup.run_summary import build_summary, remaining_after_attempt


def test_remaining_maps_goal_index_to_lap_index():
    assert remaining_after_attempt([2, 3, 5], [0, 2], True) == [2, 5]


def test_remaining_all_when_action_failed():
    assert remaining_after_attempt([1, 2], [], False) == [1, 2]


def test_remaining_none_missed():
    assert remaining_after_attempt([0, 1], [], True) == []


def _a(lap, n, missed):
    return {'lap': lap, 'attempt': n, 'sent': 6, 'missed': missed, 't_start': 0, 't_end': 1}


def test_summary_success_after_retry():
    s = build_summary(1, [_a(1, 1, [2, 3]), _a(1, 2, [])], 10.0, 40.0)
    assert s['success'] and s['first_pass_missed_waypoints'] == 2
    assert s['retry_attempts'] == 1 and s['sim_duration'] == 30.0


def test_summary_failure_when_still_missed():
    s = build_summary(2, [_a(1, 1, []), _a(2, 1, [4]), _a(2, 2, [4])], 0.0, 5.0)
    assert not s['success'] and s['laps_completed'] == 1


def test_summary_abort():
    s = build_summary(1, [_a(1, 1, [])], 0.0, 5.0, abort_reason='timeout')
    assert not s['success']
