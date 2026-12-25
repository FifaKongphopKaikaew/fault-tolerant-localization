"""Fusion gate: sits between the fault injector and the EKF (fusion:=adaptive).

    /wheel/odom --+                    +--> /adaptive_fusion/wheel/odom --> EKF odom0
    /imu/data   --+--> fusion_gate ----+--> /adaptive_fusion/imu/data   --> EKF imu0
    /health_monitor/sensor_health -----+--> /adaptive_fusion/gate (JSON, actions)

robot_localization cannot change its inputs at runtime, so the gate changes
the *measurements* instead: per channel it passes, inflates the covariance
(WARN) or drops (ERROR) according to policy.py. The health monitor keeps
watching the ungated topics, so a dropped sensor can still recover.

Fail-safe: without a health report for ``health_timeout`` s everything is
passed through unchanged (= baseline behaviour).

v2 (``odom.substitute_linear: true``, config/adaptive_fusion_v2.yaml; default
false = v1): the wheel linear channel is never dropped. On ERROR its value is
replaced by the clipped last /cmd_vel speed (variance ``substitute.variance``),
and while /wheel/odom is silent for more than ``substitute.input_timeout`` s
synthetic odometry with that speed (angular variance = drop_variance, the IMU
keeps the yaw rate) is published at ``substitute.rate`` Hz. Without any
linear-velocity input the EKF integrates a stale acceleration estimate and the
velocity runs away (see analysis/adaptive_v2/diagnosis.md).
"""

import json

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from ftl_adaptive_fusion.policy import (DROP, IMU_GYRO_COV_INDEX, ODOM_TWIST_COV_INDEX,
                                        SENSOR_CHANNELS, SUBSTITUTE, SensorPolicy,
                                        apply_covariance, drop_message, input_lost,
                                        substitute_speed)


class FusionGate(Node):

    def __init__(self):
        super().__init__('fusion_gate')
        dp = self.declare_parameter
        dp('health_topic', '/health_monitor/sensor_health')
        dp('health_timeout', 1.0)
        dp('odom.input_topic', '/wheel/odom')
        dp('odom.output_topic', '/adaptive_fusion/wheel/odom')
        dp('imu.input_topic', '/imu/data')
        dp('imu.output_topic', '/adaptive_fusion/imu/data')
        dp('odom.inflate_factor', 10.0)
        dp('imu.inflate_factor', 100.0)
        dp('drop_variance', 1.0e3)
        dp('probation_time', 2.0)
        dp('ignore_checks', ['low_rate'])
        dp('status_rate', 2.0)
        dp('odom.substitute_linear', False)       # v2; False = v1 behaviour
        dp('substitute.variance', 2.5e-3)
        dp('substitute.max_speed', 0.5)
        dp('substitute.cmd_timeout', 0.5)
        dp('substitute.cmd_topic', '/cmd_vel')
        dp('substitute.cmd_stamped', False)
        dp('substitute.input_timeout', 0.1)
        dp('substitute.rate', 30.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        ignore = tuple(p('ignore_checks') or ())
        self.substitute = bool(p('odom.substitute_linear'))
        subst = {'odom': ('linear',)} if self.substitute else {}
        self.policies = {s: SensorPolicy(ch, float(p('probation_time')), ignore,
                                         substitute_channels=subst.get(s, ()))
                         for s, ch in SENSOR_CHANNELS.items()}
        self.inflate = {s: float(p(f'{s}.inflate_factor')) for s in SENSOR_CHANNELS}
        self.drop_variance = float(p('drop_variance'))
        self.health_timeout = float(p('health_timeout'))
        self.last_health = None
        self.counts = {s: {'in': 0, 'out': 0, 'dropped': 0} for s in SENSOR_CHANNELS}
        if self.substitute:
            self.counts['odom'].update({'substituted': 0, 'synthetic': 0})

        self.pubs = {
            'odom': self.create_publisher(Odometry, p('odom.output_topic'), 10),
            'imu': self.create_publisher(Imu, p('imu.output_topic'), 10),
        }
        self.create_subscription(Odometry, p('odom.input_topic'), self._on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, p('imu.input_topic'), self._on_imu,
                                 qos_profile_sensor_data)
        self.create_subscription(String, p('health_topic'), self._on_health, 10)
        self.status_pub = self.create_publisher(String, '/adaptive_fusion/gate', 10)
        self.prev_actions = None
        self.create_timer(1.0 / float(p('status_rate')), self._status)

        if self.substitute:
            self.sub_var = float(p('substitute.variance'))
            self.sub_max = float(p('substitute.max_speed'))
            self.cmd_timeout = float(p('substitute.cmd_timeout'))
            self.input_timeout = float(p('substitute.input_timeout'))
            self.cmd = None             # (receive time, linear.x)
            self.last_odom_in = None
            self.odom_template = None
            self.synthetic_active = False
            stamped = bool(p('substitute.cmd_stamped'))
            self.create_subscription(TwistStamped if stamped else Twist,
                                     p('substitute.cmd_topic'), self._on_cmd, 10)
            self.create_timer(1.0 / float(p('substitute.rate')), self._synthesize)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_health(self, msg):
        t = self._now()
        try:
            sensors = json.loads(msg.data)['sensors']
        except (ValueError, KeyError) as e:
            self.get_logger().error(f'bad sensor_health message: {e}')
            return
        self.last_health = t
        for name, pol in self.policies.items():
            s = sensors.get(name, {})
            pol.update(s.get('level', 'OK'), s.get('checks', []), t)
        self._log_changes(t)

    def _actions(self, sensor):
        t = self._now()
        if self.last_health is None or t - self.last_health > self.health_timeout:
            if self.last_health is not None and any(
                    a != 'pass' for a in self.policies[sensor].actions.values()):
                self.get_logger().warn('no health report -> passing all data (fail-safe)')
            return self.policies[sensor].reset()
        return self.policies[sensor].actions

    def _forward(self, sensor, msg, cov_attr, index_map):
        c = self.counts[sensor]
        c['in'] += 1
        actions = self._actions(sensor)
        if drop_message(actions):
            c['dropped'] += 1
            return
        if any(a != 'pass' for a in actions.values()):
            holder = msg.twist if sensor == 'odom' else msg
            cov = apply_covariance(getattr(holder, cov_attr), actions, index_map,
                                   self.inflate[sensor], self.drop_variance,
                                   self.sub_var if self.substitute else None)
            setattr(holder, cov_attr, cov)
            if actions.get('linear') == SUBSTITUTE:
                msg.twist.twist.linear.x = self._substitute_speed()
                msg.twist.twist.linear.y = 0.0
                c['substituted'] += 1
        c['out'] += 1
        self.pubs[sensor].publish(msg)

    def _on_odom(self, msg):
        if self.substitute:
            self.last_odom_in = self._now()
            self.odom_template = msg
            if self.synthetic_active:
                self.synthetic_active = False
                self.get_logger().info(f'[{self.last_odom_in:.2f}s] wheel odometry back: '
                                       'synthetic odometry stopped')
        self._forward('odom', msg, 'covariance', ODOM_TWIST_COV_INDEX)

    # ------------------------------------------------------------- v2 substitution
    def _on_cmd(self, msg):
        tw = msg.twist if hasattr(msg, 'twist') else msg
        self.cmd = (self._now(), tw.linear.x)

    def _substitute_speed(self):
        if self.cmd is None:
            return 0.0
        return substitute_speed(self.cmd[1], self._now() - self.cmd[0],
                                self.cmd_timeout, self.sub_max)

    def _synthesize(self):
        """Wheel odometry silent: publish the substitute so the EKF keeps a speed input."""
        t = self._now()
        if self.odom_template is None or not input_lost(self.last_odom_in, t,
                                                        self.input_timeout):
            return
        if not self.synthetic_active:
            self.synthetic_active = True
            self.get_logger().warn(f'[{t:.2f}s] no wheel odometry for '
                                   f'{t - self.last_odom_in:.2f}s: publishing synthetic '
                                   'odometry (commanded speed)')
        tpl = self.odom_template
        msg = Odometry()
        msg.header.frame_id = tpl.header.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.child_frame_id = tpl.child_frame_id
        msg.pose = tpl.pose
        msg.twist.twist.linear.x = self._substitute_speed()
        msg.twist.covariance = apply_covariance(
            tpl.twist.covariance, {'linear': SUBSTITUTE, 'angular': DROP},
            ODOM_TWIST_COV_INDEX, 1.0, self.drop_variance, self.sub_var)
        self.counts['odom']['synthetic'] += 1
        self.pubs['odom'].publish(msg)

    def _on_imu(self, msg):
        self._forward('imu', msg, 'angular_velocity_covariance', IMU_GYRO_COV_INDEX)

    def _log_changes(self, t):
        actions = {s: dict(p.actions) for s, p in self.policies.items()}
        if actions != self.prev_actions:
            self.get_logger().info(f'[{t:.2f}s] gate: {actions}')
            self.prev_actions = actions
            self._status()

    def _status(self):
        t = self._now()
        status = {
            'stamp': t,
            'health_fresh': self.last_health is not None
            and t - self.last_health <= self.health_timeout,
            'actions': {s: p.actions for s, p in self.policies.items()},
            'counts': self.counts,
        }
        if self.substitute:
            status['synthetic_odom'] = self.synthetic_active
        out = String()
        out.data = json.dumps(status)
        self.status_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = FusionGate()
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
