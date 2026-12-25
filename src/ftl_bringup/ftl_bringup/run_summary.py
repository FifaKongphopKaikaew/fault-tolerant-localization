"""Per-run summary of a route experiment (ROS-free, unit tested).

route_runner records one entry per FollowWaypoints attempt. Nav2's waypoint
follower skips failed waypoints and still reports SUCCEEDED, so success has to
be derived from the missed-waypoint lists, not from the action status.
"""


def remaining_after_attempt(pending, missed_goal_indices, action_succeeded):
    """Waypoint indices (into the lap) still not reached after one attempt.

    pending: lap indices that were sent, in order.
    missed_goal_indices: indices into the *sent* goal list reported as missed.
    action_succeeded: False if the whole action failed/was cancelled -> all missed.
    """
    if not action_succeeded:
        return list(pending)
    missed = {int(i) for i in missed_goal_indices}
    return [p for k, p in enumerate(pending) if k in missed]


def build_summary(scenario_laps, attempts, t_start, t_end, abort_reason=''):
    """attempts: list of dicts {lap, attempt, sent, missed, t_start, t_end}."""
    first_pass_missed = sum(len(a['missed']) for a in attempts if a['attempt'] == 1)
    laps_done = {}
    for a in attempts:
        laps_done[a['lap']] = not a['missed']
    completed = (not abort_reason and len(laps_done) == scenario_laps
                 and all(laps_done.values()))
    return {
        'success': bool(completed),
        'abort_reason': abort_reason,
        'laps_requested': scenario_laps,
        'laps_completed': sum(1 for v in laps_done.values() if v),
        'first_pass_missed_waypoints': first_pass_missed,
        'retry_attempts': sum(1 for a in attempts if a['attempt'] > 1),
        'sim_start': t_start,
        'sim_end': t_end,
        'sim_duration': round(t_end - t_start, 3),
        'attempts': attempts,
    }
