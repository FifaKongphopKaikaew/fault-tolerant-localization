"""Per-sensor gating policy, independent of ROS so it can be unit tested.

The health monitor reports, per sensor, a level (OK/WARN/ERROR/STALE) and the
list of active checks. The gate turns that into an action per measurement
*channel* (the part of the message the EKF fuses):

* OK    -> ``pass``    : forward unchanged
* WARN  -> ``inflate`` : multiply the channel variance by ``inflate_factor``
* ERROR -> ``drop``    : remove the channel (variance set to ``drop_variance``);
                         if every channel of a message is dropped the message
                         is not forwarded at all

Channels: wheel odometry has ``linear`` (vx, vy) and ``angular`` (vyaw); the
IMU only has ``angular`` (the EKF fuses gyro z only). Checks that point at a
single channel (yaw-rate voting -> angular, linear speed vs command -> linear)
only affect that channel, so a yaw-rate fault on the wheels keeps their linear
velocity in the filter.

After a channel leaves ERROR it stays at least ``inflate`` for
``probation_time`` seconds (re-admit a recovered sensor carefully).

v2 option (``substitute_channels``, off by default = v1 behaviour): a channel
listed there is not dropped on ERROR but *substituted* (action
``substitute``). Used for the wheel-odometry linear channel, the EKF's only
source of linear velocity: with its variance at ``drop_variance`` the EKF keeps
integrating its last acceleration estimate and the velocity runs away
(analysis/adaptive_v2/diagnosis.md). The gate node replaces the value by a
bounded estimate (``substitute_speed``: the commanded speed, clipped) with
``substitute_variance``. A message with a substituted channel is always
forwarded.

All times are float seconds (sim time).
"""

PASS, INFLATE, DROP, SUBSTITUTE = 'pass', 'inflate', 'drop', 'substitute'
OK, WARN, ERROR, STALE = 'OK', 'WARN', 'ERROR', 'STALE'
_RANK = {OK: 0, STALE: 0, WARN: 1, ERROR: 2}
_ACTION = {0: PASS, 1: INFLATE, 2: DROP}

# Level of each health_monitor check (mirrors CHECK_LEVELS in
# ftl_health_monitor/health_monitor_node.py). Unknown checks count as WARN.
DEFAULT_CHECK_LEVELS = {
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

# Checks that concern one channel only; all others affect every channel.
DEFAULT_CHECK_CHANNELS = {
    'yaw_rate_vote': ('angular',),
    'linear_velocity_vs_cmd': ('linear',),
}

SENSOR_CHANNELS = {
    'odom': ('linear', 'angular'),
    'imu': ('angular',),
}

# Indices of the channel variances in the covariance arrays the EKF reads.
# Odometry twist covariance is 6x6 row-major (vx, vy, vz, vroll, vpitch, vyaw);
# IMU angular_velocity_covariance is 3x3 row-major.
ODOM_TWIST_COV_INDEX = {'linear': (0, 7), 'angular': (35,)}
IMU_GYRO_COV_INDEX = {'angular': (0, 4, 8)}


def effective_level(level, checks, ignore_checks=(), check_levels=None):
    """Sensor level after removing ignored checks.

    ``level``/``checks`` are what the health monitor published. STALE (no data
    yet) maps to OK: there is nothing to gate.
    """
    check_levels = check_levels or DEFAULT_CHECK_LEVELS
    if level in (OK, STALE):
        return OK
    relevant = [c for c in checks if c not in ignore_checks]
    if not relevant:
        # level raised only by ignored checks (or no reason given at all)
        return OK if checks else level
    return max((check_levels.get(c, WARN) for c in relevant), key=_RANK.get)


def channel_levels(level, checks, channels, ignore_checks=(), check_levels=None,
                   check_channels=None):
    """Worst level per channel, from the active (non-ignored) checks."""
    check_levels = check_levels or DEFAULT_CHECK_LEVELS
    check_channels = DEFAULT_CHECK_CHANNELS if check_channels is None else check_channels
    out = {ch: OK for ch in channels}
    if level in (OK, STALE):
        return out
    relevant = [c for c in checks if c not in ignore_checks]
    if not relevant and not checks:
        return {ch: level for ch in channels}
    for c in relevant:
        lvl = check_levels.get(c, WARN)
        for ch in check_channels.get(c, channels):
            if ch in out and _RANK[lvl] > _RANK[out[ch]]:
                out[ch] = lvl
    return out


class SensorPolicy:
    """Stateful per-sensor policy (adds the probation period)."""

    def __init__(self, channels, probation_time=2.0, ignore_checks=(),
                 check_levels=None, check_channels=None, substitute_channels=()):
        self.channels = tuple(channels)
        self.substitute_channels = tuple(substitute_channels)
        self.probation_time = float(probation_time)
        self.ignore_checks = tuple(ignore_checks)
        self.check_levels = check_levels
        self.check_channels = check_channels
        self._last_drop = {ch: None for ch in self.channels}
        self.actions = {ch: PASS for ch in self.channels}

    def update(self, level, checks, t):
        """Returns {channel: action} for the health report received at ``t``."""
        levels = channel_levels(level, checks, self.channels, self.ignore_checks,
                                self.check_levels, self.check_channels)
        actions = {}
        for ch in self.channels:
            rank = _RANK[levels[ch]]
            if rank == 2:
                self._last_drop[ch] = t
            elif self._last_drop[ch] is not None and \
                    t - self._last_drop[ch] < self.probation_time:
                rank = max(rank, 1)
            action = _ACTION[rank]
            if action == DROP and ch in self.substitute_channels:
                action = SUBSTITUTE
            actions[ch] = action
        self.actions = actions
        return actions

    def reset(self):
        """Fail-safe (e.g. no health data): pass everything."""
        self._last_drop = {ch: None for ch in self.channels}
        self.actions = {ch: PASS for ch in self.channels}
        return self.actions


def drop_message(actions):
    """True if every channel is dropped -> do not forward the message."""
    return bool(actions) and all(a == DROP for a in actions.values())


def apply_covariance(cov, actions, index_map, inflate_factor, drop_variance,
                     substitute_variance=None):
    """Return a new covariance list with the channel variances changed.

    INFLATE multiplies the diagonal entry by ``inflate_factor``; DROP sets it to
    ``max(drop_variance, current)``; SUBSTITUTE sets it to
    ``substitute_variance`` (the variance of the substituted value, which
    replaces the measurement). Off-diagonal terms are left alone (they are zero
    in this pipeline).
    """
    out = list(cov)
    for ch, action in actions.items():
        for i in index_map.get(ch, ()):
            if action == INFLATE:
                out[i] = out[i] * inflate_factor
            elif action == DROP:
                out[i] = max(drop_variance, out[i])
            elif action == SUBSTITUTE:
                if substitute_variance is None:
                    raise ValueError('SUBSTITUTE action needs substitute_variance')
                out[i] = substitute_variance
    return out


def substitute_speed(cmd_speed, cmd_age, cmd_timeout=0.5, max_speed=0.5):
    """Bounded stand-in for the forward speed when the wheels cannot be trusted.

    The last velocity command (``cmd_speed``, received ``cmd_age`` s ago),
    clipped to +-``max_speed``. A command older than ``cmd_timeout`` (or none
    at all) means the controller is idle -> 0 (Nav2 ends every goal with a
    zero command). This is a model, not a measurement: it is wrong when the
    robot is blocked, hence the larger variance the gate attaches to it.
    """
    if cmd_speed is None or cmd_age is None or cmd_age > cmd_timeout or cmd_age < 0.0:
        return 0.0
    return max(-max_speed, min(max_speed, float(cmd_speed)))


def input_lost(last_input_t, t, timeout):
    """True if a sensor that has published before has been silent > ``timeout`` s."""
    return last_input_t is not None and t - last_input_t > timeout
