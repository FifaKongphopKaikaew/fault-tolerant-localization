"""System state machine NORMAL / DEGRADED / CRITICAL / RECOVERING.

ROS-free so it can be unit tested. All times are float seconds (sim time).

Severity (``assess``) is computed from the *effective* sensor levels (see
policy.effective_level), i.e. after ignoring checks the gate does not act on:

* CRITICAL (2) if
    - the fused output (/odom) is ERROR, or
    - both odometry sources (wheel odom and IMU) are ERROR, or
    - the LiDAR is ERROR together with wheel odom or IMU (dead reckoning on a
      degraded source), or
    - the LiDAR has been ERROR longer than ``max_dead_reckoning_time``
      (drift of unaided dead reckoning grows with time), or
    - no health report for ``health_timeout`` (monitor dead: we are blind).
* DEGRADED (1) if any monitored sensor is ERROR, or WARN and listed in
  ``degrade_on_warn``.
* otherwise OK (0).

Transitions (``StateMachine.update``):

* any state -> CRITICAL  as soon as severity is 2
* any state -> DEGRADED  as soon as severity is 1 (also CRITICAL -> DEGRADED)
* DEGRADED/CRITICAL -> RECOVERING when severity drops to 0
* RECOVERING -> NORMAL   after severity stayed 0 for ``recovering_hold`` s
  (any new fault during RECOVERING goes straight back to DEGRADED/CRITICAL)

Entering a worse state is immediate (the health monitor already debounces its
checks); leaving it is slow on purpose (hysteresis via RECOVERING).
"""

NORMAL, DEGRADED, CRITICAL, RECOVERING = 'NORMAL', 'DEGRADED', 'CRITICAL', 'RECOVERING'
STATES = (NORMAL, DEGRADED, CRITICAL, RECOVERING)
# numeric code, e.g. for plots / diagnostics
STATE_CODES = {NORMAL: 0, RECOVERING: 1, DEGRADED: 2, CRITICAL: 3}

SEV_OK, SEV_DEGRADED, SEV_CRITICAL = 0, 1, 2


class ConditionTimer:
    """How long a boolean condition has been continuously true."""

    def __init__(self):
        self._since = None

    def update(self, condition, t):
        if not condition:
            self._since = None
            return 0.0
        if self._since is None:
            self._since = t
        return t - self._since


def assess(levels, scan_error_duration=0.0, max_dead_reckoning_time=15.0,
           degrade_on_warn=('odom', 'imu', 'scan', 'fused', 'system'),
           health_stale=False):
    """Severity and human-readable reasons from effective sensor levels.

    levels: {sensor: 'OK'|'WARN'|'ERROR'} for odom, imu, scan, fused, system
    (missing sensors count as OK).
    """
    lv = {k: levels.get(k, 'OK') for k in ('odom', 'imu', 'scan', 'fused', 'system')}
    lv.update({k: v for k, v in levels.items() if k not in lv})
    err = {k for k, v in lv.items() if v == 'ERROR'}
    warn = {k for k, v in lv.items() if v == 'WARN'}

    critical = []
    if health_stale:
        critical.append('health_monitor_stale')
    if 'fused' in err:
        critical.append('fused_output_lost')
    if {'odom', 'imu'} <= err:
        critical.append('no_odometry_source')
    if 'scan' in err and err & {'odom', 'imu'}:
        critical.append('dead_reckoning_on_faulty_sensor')
    if 'scan' in err and scan_error_duration > max_dead_reckoning_time:
        critical.append('dead_reckoning_too_long')
    if critical:
        return SEV_CRITICAL, critical + sorted(f'{k}_error' for k in err)

    degraded = sorted(f'{k}_error' for k in err)
    degraded += sorted(f'{k}_warn' for k in warn if k in degrade_on_warn)
    if degraded:
        return SEV_DEGRADED, degraded
    return SEV_OK, []


class StateMachine:

    def __init__(self, recovering_hold=3.0, initial=NORMAL):
        self.recovering_hold = float(recovering_hold)
        self.state = initial
        self.since = None          # time of the last transition
        self._recovering_since = None

    def update(self, severity, t):
        """Feed the current severity; returns (state, changed)."""
        prev = self.state
        if self.since is None:
            self.since = t
        if severity >= SEV_CRITICAL:
            new = CRITICAL
        elif severity == SEV_DEGRADED:
            new = DEGRADED
        elif prev in (DEGRADED, CRITICAL):
            new = RECOVERING
        elif prev == RECOVERING:
            new = NORMAL if t - self._recovering_since >= self.recovering_hold else RECOVERING
        else:
            new = NORMAL
        if new == RECOVERING and prev != RECOVERING:
            self._recovering_since = t
        changed = new != prev
        if changed:
            self.state = new
            self.since = t
        return self.state, changed
