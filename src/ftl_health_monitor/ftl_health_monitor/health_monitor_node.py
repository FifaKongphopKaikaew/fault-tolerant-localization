"""Sensor health monitor node.

Watches the sensor streams the EKF consumes (after the fault injector) and
decides, per sensor, whether the data can be trusted.

Checks
------
=====================  =====  ===================================================
check                  level  detects
=====================  =====  ===================================================
timeout                ERROR  dropout (no message for ``timeout`` s)
low_rate               WARN   partial dropout / overloaded driver
high_latency           WARN   delayed data or wrong timestamps (now - stamp)
frozen                 ERROR  stuck sensor (bit-identical payload N times)
spikes                 WARN   isolated outliers on key signals (3-point test)
yaw_rate_vote          ERROR  2-out-of-3 voting on yaw rate: wheel odom vs IMU
                              gyro vs commanded /cmd_vel -> bias, drift, slip
linear_velocity_vs_cmd ERROR  wheel odom speed disagrees with command -> slip
=====================  =====  ===================================================

Every raw condition goes through a Debounce (confirm / clear time) so alarms
do not flicker.

Outputs
-------
* ``/diagnostics`` (diagnostic_msgs/DiagnosticArray): one status per sensor,
  viewable with ``rqt_robot_monitor`` or Foxglove.
* ``/health_monitor/sensor_health`` (std_msgs/String, JSON): compact summary for
  the state machine / adaptive fusion layer (part 4).
* ``/health_monitor/events`` (std_msgs/String, JSON): one message per level
  change, used to compute detection delay against the fault injector labels.

Known limitation (by design, a starting point): the voting uses /cmd_vel as
the third opinion, so it assumes the robot follows its command. Collisions or
a stuck robot show up as ``cmd_tracking`` warnings on the system status.
"""

import json
import math
import statistics

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

from ftl_health_monitor.checks import (ERROR, LEVEL_NAMES, OK, STALE, WARN, Debounce,
                                       Ema, FrozenDetector, RateTracker, SpikeDetector,
                                       vote_three)

SENSORS = {
    # name: (msg type, default topic, expected Hz, timeout s, frozen N)
    'odom': (Odometry, '/wheel/odom', 30.0, 0.3, 15),
    'imu': (Imu, '/imu/data', 100.0, 0.1, 30),
    'scan': (LaserScan, '/scan', 5.0, 0.8, 4),
    'fused': (Odometry, '/odom', 30.0, 0.3, 0),
}
CHECK_LEVELS = {
    'timeout': ERROR,
    'low_rate': WARN,
    'high_latency': WARN,
    'frozen': ERROR,
    'spikes': WARN,
    'yaw_rate_vote': ERROR,
    'linear_velocity_vs_cmd': ERROR,
    # system-level
    'yaw_rate_unattributed': WARN,
    'cmd_tracking': WARN,
}


def _stamp_sec(stamp):
    return Time.from_msg(stamp).nanoseconds * 1e-9


class SensorState:

    def __init__(self, name, expected_rate, timeout, min_rate_ratio, max_latency,
                 frozen_n, rate_window, confirm, clear):
        self.name = name
        self.expected_rate = expected_rate
        self.timeout = timeout
        self.min_rate_ratio = min_rate_ratio
        self.max_latency = max_latency
        self.rate = RateTracker(rate_window)
        self.latencies = []
        self.last_rx = None
        self.frozen = FrozenDetector(frozen_n, ignore_all_zero=(name != 'scan')) \
            if frozen_n > 0 else None
        self.spikes = {}
        self.raw = {}
        self.debounce = {}
        self.confirm = confirm
        self.clear = clear
        self.metrics = {}
        self.level = STALE

    def received(self, t, stamp_sec):
        self.last_rx = t
        self.rate.add(t)
        self.latencies.append(t - stamp_sec)
        if len(self.latencies) > 20:
            self.latencies.pop(0)

    def set_raw(self, check, value):
        self.raw[check] = value

    def evaluate(self, t):
        """Run debounces; returns (level, list of active checks)."""
        if self.last_rx is None:
            self.level = STALE
            return STALE, ['no_data_yet']
        active = []
        for check, cond in self.raw.items():
            if check not in self.debounce:
                confirm = 0.0 if check == 'timeout' else self.confirm
                self.debounce[check] = Debounce(confirm, self.clear)
            if self.debounce[check].update(bool(cond), t):
                active.append(check)
        self.level = max([CHECK_LEVELS[c] for c in active], default=OK)
        return self.level, sorted(active)


class HealthMonitor(Node):

    def __init__(self):
        super().__init__('health_monitor')
        dp = self.declare_parameter
        dp('eval_rate', 20.0)
        dp('diagnostics_rate', 5.0)
        dp('confirm_time', 0.5)
        dp('clear_time', 2.0)
        dp('rate_window', 2.0)
        dp('min_rate_ratio', 0.6)
        dp('max_latency', 0.15)
        dp('spike_window_size', 40)
        dp('spike_k', 6.0)
        dp('spike_count_window', 2.0)
        dp('spike_max_count', 3)
        dp('ema_tau', 0.3)
        dp('cmd_topic', '/cmd_vel')
        dp('cmd_timeout', 1.0)
        dp('cmd_vel_stamped', False)
        dp('yaw_rate_threshold', 0.08)
        dp('yaw_rate_rel_threshold', 0.2)
        dp('linear_threshold', 0.04)
        dp('linear_rel_threshold', 0.15)
        dp('hardware_id', 'ftl_turtlebot3')
        for name, (_, topic, rate, timeout, frozen_n) in SENSORS.items():
            dp(f'{name}.topic', topic)
            dp(f'{name}.expected_rate', rate)
            dp(f'{name}.timeout', timeout)
            dp(f'{name}.frozen_count', frozen_n)
        dp('spike_floor.odom_linear_x', 0.15)
        dp('spike_floor.odom_angular_z', 0.3)
        dp('spike_floor.imu_angular_velocity_z', 0.3)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        self.sensors = {}
        for name, (msg_type, _, _, _, _) in SENSORS.items():
            self.sensors[name] = SensorState(
                name, float(p(f'{name}.expected_rate')), float(p(f'{name}.timeout')),
                float(p('min_rate_ratio')), float(p('max_latency')),
                int(p(f'{name}.frozen_count')), float(p('rate_window')),
                float(p('confirm_time')), float(p('clear_time')))
            self.create_subscription(msg_type, p(f'{name}.topic'),
                                     lambda m, n=name: self._on_sensor(n, m),
                                     qos_profile_sensor_data)

        mk_spike = lambda floor: SpikeDetector(  # noqa: E731
            int(p('spike_window_size')), float(p('spike_k')), float(floor),
            float(p('spike_count_window')))
        self.sensors['odom'].spikes = {
            'linear_x': mk_spike(p('spike_floor.odom_linear_x')),
            'angular_z': mk_spike(p('spike_floor.odom_angular_z')),
        }
        self.sensors['imu'].spikes = {
            'angular_velocity_z': mk_spike(p('spike_floor.imu_angular_velocity_z')),
        }

        self.system = SensorState('system', 1.0, math.inf, 0.0, math.inf, 0, 1.0,
                                  float(p('confirm_time')), float(p('clear_time')))
        self.system.last_rx = 0.0

        self.latest = {}      # source -> (value, receive time)
        tau = float(p('ema_tau'))
        self.ema = {k: Ema(tau) for k in ('odom_wz', 'imu_wz', 'cmd_wz', 'odom_vx', 'cmd_vx')}
        if bool(p('cmd_vel_stamped')):
            self.create_subscription(TwistStamped, p('cmd_topic'),
                                     lambda m: self._on_cmd(m.twist), 10)
        else:
            self.create_subscription(Twist, p('cmd_topic'), self._on_cmd, 10)

        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.summary_pub = self.create_publisher(String, '/health_monitor/sensor_health', 10)
        self.event_pub = self.create_publisher(String, '/health_monitor/events', 10)
        self.prev_levels = {}
        self.diag_every = max(1, int(round(float(p('eval_rate')) / float(p('diagnostics_rate')))))
        self.tick = 0
        self.create_timer(1.0 / float(p('eval_rate')), self._evaluate)

    # ------------------------------------------------------------ callbacks
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_sensor(self, name, msg):
        t = self._now()
        s = self.sensors[name]
        s.received(t, _stamp_sec(msg.header.stamp))
        if name == 'odom':
            vx, wz = msg.twist.twist.linear.x, msg.twist.twist.angular.z
            payload = (vx, wz)
            s.spikes['linear_x'].add(vx, t)
            s.spikes['angular_z'].add(wz, t)
            self.latest['odom_vx'] = (vx, t)
            self.latest['odom_wz'] = (wz, t)
        elif name == 'imu':
            av, la = msg.angular_velocity, msg.linear_acceleration
            payload = (av.x, av.y, av.z, la.x, la.y, la.z)
            s.spikes['angular_velocity_z'].add(av.z, t)
            self.latest['imu_wz'] = (av.z, t)
        elif name == 'scan':
            payload = (hash(tuple(msg.ranges)),)
        else:
            payload = None
        if s.frozen is not None and payload is not None:
            s.frozen.add(payload)

    def _on_cmd(self, msg):
        t = self._now()
        self.latest['cmd_vx'] = (msg.linear.x, t)
        self.latest['cmd_wz'] = (msg.angular.z, t)

    # ----------------------------------------------------------- evaluation
    def _evaluate(self):
        t = self._now()
        if t <= 0.0:
            return
        p = self.p
        for name, s in self.sensors.items():
            if s.last_rx is None:
                continue
            age = t - s.last_rx
            rate = s.rate.rate(t)
            latency = statistics.median(s.latencies) if s.latencies else 0.0
            timed_out = age > s.timeout
            s.set_raw('timeout', timed_out)
            s.set_raw('low_rate', (not timed_out) and rate < s.min_rate_ratio * s.expected_rate)
            s.set_raw('high_latency', (not timed_out) and latency > s.max_latency)
            if s.frozen is not None:
                s.set_raw('frozen', (not timed_out) and s.frozen.frozen())
            if s.spikes:
                n_spikes = sum(d.count(t) for d in s.spikes.values())
                s.set_raw('spikes', n_spikes > int(p('spike_max_count')))
                s.metrics['spikes_in_window'] = n_spikes
            s.metrics.update({'age_s': age, 'rate_hz': rate, 'latency_s': latency})

        self._consistency(t)

        summary = {'stamp': t, 'sensors': {}}
        statuses = []
        all_states = dict(self.sensors)
        all_states['system'] = self.system
        for name, s in all_states.items():
            level, checks = s.evaluate(t)
            summary['sensors'][name] = {'level': LEVEL_NAMES[level], 'checks': checks}
            prev = self.prev_levels.get(name)
            if prev != level:
                self._event(t, name, prev, level, checks)
                self.prev_levels[name] = level
            statuses.append(self._status(name, s, level, checks))
        # Overall = worst sensor, ranked OK < STALE < WARN < ERROR, so a sensor
        # without data yet (STALE) never hides a real ERROR elsewhere.
        rank = {OK: 0, STALE: 1, WARN: 2, ERROR: 3}
        levels = [v for k, v in self.prev_levels.items() if k != 'system']
        worst = max(levels, key=rank.get, default=STALE)
        summary['overall'] = LEVEL_NAMES[worst]

        out = String()
        out.data = json.dumps(summary)
        self.summary_pub.publish(out)

        self.tick += 1
        if self.tick % self.diag_every == 0:
            arr = DiagnosticArray()
            arr.header.stamp = self.get_clock().now().to_msg()
            arr.status = statuses
            self.diag_pub.publish(arr)

    def _fresh(self, key, t, max_age):
        item = self.latest.get(key)
        if item is None or t - item[1] > max_age:
            return None
        return self.ema[key].add(item[0], t)

    def _consistency(self, t):
        p = self.p
        odom, imu = self.sensors['odom'], self.sensors['imu']
        cmd_timeout = float(p('cmd_timeout'))
        odom_wz = self._fresh('odom_wz', t, odom.timeout)
        imu_wz = self._fresh('imu_wz', t, imu.timeout)
        cmd_wz = self._fresh('cmd_wz', t, cmd_timeout)
        odom_vx = self._fresh('odom_vx', t, odom.timeout)
        cmd_vx = self._fresh('cmd_vx', t, cmd_timeout)

        odom_suspect = imu_suspect = unattributed = cmd_bad = False
        if odom_wz is not None and imu_wz is not None:
            if cmd_wz is not None:
                thr = float(p('yaw_rate_threshold')) + float(p('yaw_rate_rel_threshold')) * abs(cmd_wz)
                suspect, res = vote_three(odom_wz, imu_wz, cmd_wz, thr)
                odom_suspect = suspect == 'a'
                imu_suspect = suspect == 'b'
                cmd_bad = suspect == 'c'
                unattributed = suspect == 'ambiguous'
                self.system.metrics.update({'yaw_res_odom_imu': res[0], 'yaw_res_odom_cmd': res[1],
                                            'yaw_res_imu_cmd': res[2], 'yaw_threshold': thr})
            else:
                res = abs(odom_wz - imu_wz)
                unattributed = res > float(p('yaw_rate_threshold'))
                self.system.metrics.update({'yaw_res_odom_imu': res})
        odom.set_raw('yaw_rate_vote', odom_suspect)
        imu.set_raw('yaw_rate_vote', imu_suspect)
        self.system.set_raw('yaw_rate_unattributed', unattributed)
        self.system.set_raw('cmd_tracking', cmd_bad)

        slip = False
        if odom_vx is not None and cmd_vx is not None:
            thr = float(p('linear_threshold')) + float(p('linear_rel_threshold')) * abs(cmd_vx)
            res = abs(odom_vx - cmd_vx)
            slip = res > thr
            self.system.metrics.update({'lin_res_odom_cmd': res, 'lin_threshold': thr})
        odom.set_raw('linear_velocity_vs_cmd', slip)

    # -------------------------------------------------------------- outputs
    def _status(self, name, s, level, checks):
        st = DiagnosticStatus()
        st.name = f'ftl_health/{name}'
        st.hardware_id = str(self.p('hardware_id'))
        st.level = bytes([level])
        st.message = 'OK' if not checks else ', '.join(checks)
        st.values = [KeyValue(key=k, value=f'{v:.4f}' if isinstance(v, float) else str(v))
                     for k, v in sorted(s.metrics.items())]
        return st

    def _event(self, t, name, prev, level, checks):
        log = self.get_logger()
        text = f'[{t:.2f}s] {name}: {LEVEL_NAMES.get(prev, "-")} -> {LEVEL_NAMES[level]} {checks}'
        if level in (WARN, ERROR):
            log.warn(text)
        else:
            log.info(text)
        out = String()
        out.data = json.dumps({'stamp': t, 'sensor': name,
                               'from': LEVEL_NAMES.get(prev), 'to': LEVEL_NAMES[level],
                               'checks': checks})
        self.event_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = HealthMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
