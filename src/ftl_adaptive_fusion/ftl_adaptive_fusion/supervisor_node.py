"""Supervisor: system state machine + Nav2 speed limit (fusion:=adaptive).

Inputs : /health_monitor/sensor_health (JSON from the health monitor)
Outputs: /adaptive_fusion/state   (std_msgs/String JSON, every evaluation)
         /adaptive_fusion/events  (std_msgs/String JSON, one per state change)
         /diagnostics             (status 'ftl_adaptive/state')
         /speed_limit             (nav2_msgs/SpeedLimit; topic of Nav2 Jazzy
                                   controller_server param speed_limit_topic)

State rules: see state_machine.py. The speed limit per state is a percentage
of the controller's maximum speed; 0 = no limit (Nav2 convention).

LiDAR loss and Nav2's collision_monitor: with a stale scan source the
collision monitor publishes zero velocity ("Robot to stop due to invalid
source") so the robot cannot dead-reckon through the gap. While the LiDAR is
ERROR the supervisor sets ``<source>.enabled = false`` on the collision
monitor (a dynamic parameter in Jazzy) and re-enables it when the LiDAR is
back. The robot then drives slowly (DEGRADED speed limit) on the costmaps'
last obstacle picture.
"""

import json

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from std_msgs.msg import String

from ftl_adaptive_fusion.policy import effective_level
from ftl_adaptive_fusion.state_machine import (CRITICAL, DEGRADED, NORMAL, RECOVERING,
                                               STATE_CODES, ConditionTimer, StateMachine,
                                               assess)

SENSORS = ('odom', 'imu', 'scan', 'fused', 'system')
DIAG_LEVEL = {NORMAL: DiagnosticStatus.OK, RECOVERING: DiagnosticStatus.OK,
              DEGRADED: DiagnosticStatus.WARN, CRITICAL: DiagnosticStatus.ERROR}


class Supervisor(Node):

    def __init__(self):
        super().__init__('adaptive_supervisor')
        dp = self.declare_parameter
        dp('health_topic', '/health_monitor/sensor_health')
        dp('health_timeout', 1.0)
        dp('eval_rate', 10.0)
        dp('diagnostics_rate', 2.0)
        dp('recovering_hold', 3.0)
        dp('max_dead_reckoning_time', 15.0)
        dp('ignore_checks', ['low_rate'])
        dp('degrade_on_warn', ['odom', 'imu', 'scan', 'fused', 'system'])
        dp('speed_limit.enabled', True)
        dp('speed_limit.topic', '/speed_limit')
        dp('speed_limit.republish_period', 1.0)
        dp('speed_limit.normal', 0.0)
        dp('speed_limit.recovering', 80.0)
        dp('speed_limit.degraded', 60.0)
        dp('speed_limit.critical', 30.0)
        dp('hardware_id', 'ftl_turtlebot3')
        dp('collision_monitor.toggle_scan_source', True)
        dp('collision_monitor.node', '/collision_monitor')
        dp('collision_monitor.source', 'scan')
        dp('collision_monitor.retry_period', 1.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p

        self.sm = StateMachine(float(p('recovering_hold')))
        self.scan_timer = ConditionTimer()
        self.ignore = tuple(p('ignore_checks') or ())
        self.degrade_on_warn = tuple(p('degrade_on_warn') or ())
        self.health = None
        self.last_health = None
        self.limits = {s: float(p(f'speed_limit.{s.lower()}'))
                       for s in (NORMAL, RECOVERING, DEGRADED, CRITICAL)}
        self.limit_enabled = bool(p('speed_limit.enabled'))
        self.limit_period = float(p('speed_limit.republish_period'))
        self.last_limit_pub = None
        self.reasons = []
        self.effective = {}

        self.create_subscription(String, p('health_topic'), self._on_health, 10)
        self.state_pub = self.create_publisher(String, '/adaptive_fusion/state', 10)
        self.event_pub = self.create_publisher(String, '/adaptive_fusion/events', 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.limit_pub = self.create_publisher(SpeedLimit, p('speed_limit.topic'), 10)
        self.diag_every = max(1, int(round(float(p('eval_rate')) / float(p('diagnostics_rate')))))
        self.tick = 0
        self.create_timer(1.0 / float(p('eval_rate')), self._evaluate)

        self.cm_client = None
        if bool(p('collision_monitor.toggle_scan_source')):
            self.cm_client = AsyncParameterClient(self, str(p('collision_monitor.node')))
            self.cm_param = f"{p('collision_monitor.source')}.enabled"
            self.cm_retry = float(p('collision_monitor.retry_period'))
            self.cm_confirmed = True          # stock config: source enabled
            self.cm_last_try = None
            self.cm_future = None

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_health(self, msg):
        try:
            self.health = json.loads(msg.data)['sensors']
            self.last_health = self._now()
        except (ValueError, KeyError) as e:
            self.get_logger().error(f'bad sensor_health message: {e}')

    def _evaluate(self):
        t = self._now()
        if t <= 0.0 or self.last_health is None:
            return       # nothing known yet: stay NORMAL, publish nothing
        stale = t - self.last_health > float(self.p('health_timeout'))
        sensors = self.health or {}
        self.effective = {
            name: effective_level(sensors.get(name, {}).get('level', 'OK'),
                                  sensors.get(name, {}).get('checks', []), self.ignore)
            for name in SENSORS}
        scan_err = self.scan_timer.update(self.effective['scan'] == 'ERROR', t)
        severity, self.reasons = assess(
            self.effective, scan_err, float(self.p('max_dead_reckoning_time')),
            self.degrade_on_warn, health_stale=stale)
        prev = self.sm.state
        state, changed = self.sm.update(severity, t)
        if changed:
            self._event(t, prev, state)
        self._publish_limit(t, changed)
        self._collision_monitor_source(t, self.effective['scan'] != 'ERROR')

        out = String()
        out.data = json.dumps({
            'stamp': t, 'state': state, 'code': STATE_CODES[state], 'since': self.sm.since,
            'severity': severity, 'reasons': self.reasons, 'sensors': self.effective,
            'scan_error_duration': scan_err,
            'speed_limit': self.limits[state] if self.limit_enabled else None,
        })
        self.state_pub.publish(out)

        self.tick += 1
        if self.tick % self.diag_every == 0:
            self._diagnostics(t, state)

    def _event(self, t, prev, state):
        text = f'[{t:.2f}s] state {prev} -> {state} {self.reasons}'
        if state in (DEGRADED, CRITICAL):
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        out = String()
        out.data = json.dumps({'stamp': t, 'from': prev, 'to': state, 'reasons': self.reasons,
                               'sensors': self.effective})
        self.event_pub.publish(out)

    def _publish_limit(self, t, changed):
        if not self.limit_enabled:
            return
        if not changed and self.last_limit_pub is not None and \
                t - self.last_limit_pub < self.limit_period:
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = True
        msg.speed_limit = self.limits[self.sm.state]
        self.limit_pub.publish(msg)
        self.last_limit_pub = t

    def _collision_monitor_source(self, t, wanted):
        """Keep collision_monitor's scan source enabled iff the LiDAR is usable."""
        if self.cm_client is None:
            return
        if self.cm_future is not None:
            if not self.cm_future.done():
                return
            try:
                ok = all(r.successful for r in self.cm_future.result().results)
            except Exception:     # noqa: BLE001  service error -> retry
                ok = False
            if ok:
                self.cm_confirmed = self.cm_requested
                self.get_logger().info(f'[{t:.2f}s] collision_monitor {self.cm_param} = '
                                       f'{self.cm_requested}')
            else:
                self.get_logger().warn(f'collision_monitor rejected {self.cm_param}='
                                       f'{self.cm_requested}; retrying')
            self.cm_future = None
        if wanted == self.cm_confirmed:
            return
        if self.cm_last_try is not None and t - self.cm_last_try < self.cm_retry:
            return
        self.cm_last_try = t
        if not self.cm_client.services_are_ready():
            self.get_logger().warn('collision_monitor parameter service not ready',
                                   throttle_duration_sec=5.0)
            return
        self.cm_requested = wanted
        self.cm_future = self.cm_client.set_parameters([Parameter(self.cm_param, value=wanted)])

    def _diagnostics(self, t, state):
        st = DiagnosticStatus()
        st.name = 'ftl_adaptive/state'
        st.hardware_id = str(self.p('hardware_id'))
        st.level = DIAG_LEVEL[state]
        st.message = state if not self.reasons else f"{state}: {', '.join(self.reasons)}"
        values = {'state_code': STATE_CODES[state], 'since': f'{self.sm.since:.2f}'}
        if self.limit_enabled:
            values['speed_limit_percent'] = self.limits[state]
        values.update({f'effective/{k}': v for k, v in self.effective.items()})
        st.values = [KeyValue(key=k, value=str(v)) for k, v in sorted(values.items())]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.diag_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = Supervisor()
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
