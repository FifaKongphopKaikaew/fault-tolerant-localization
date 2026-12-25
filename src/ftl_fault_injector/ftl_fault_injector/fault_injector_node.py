"""Fault injector node.

Sits between the simulator and the estimator::

    /odom_raw  --+                       +--> /wheel/odom
    /imu_raw   --+--> fault_injector ----+--> /imu/data
    /scan_raw  --+                       +--> /scan
                                         +--> /fault_injector/active_faults (JSON labels)

Besides injecting scripted faults it does the "driver" work the simulator does not:

* sets frame ids and covariances (Gazebo publishes zero covariance, which the EKF
  cannot use);
* adds nominal Gaussian noise to wheel odometry (the Gazebo diff drive is
  noiseless; IMU and LiDAR noise are added in the SDF instead);
* re-integrates the wheel odometry pose from the (noisy, possibly faulty)
  twist so that /wheel/odom drifts like real dead reckoning.

Scenario time ``t`` starts at the first sensor message received (sim time), so
``start: 20`` means 20 s after the simulation starts streaming data.
"""

import collections
import copy
import json
import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

from ftl_fault_injector.faults import SENSOR_FIELDS, Scenario

MSG_TYPES = {'odom': Odometry, 'imu': Imu, 'scan': LaserScan}
DEFAULT_TOPICS = {
    'odom': ('/odom_raw', '/wheel/odom', 'odom'),
    'imu': ('/imu_raw', '/imu/data', 'imu_link'),
    'scan': ('/scan_raw', '/scan', 'base_scan'),
}


def _get(msg, path):
    obj = msg
    for p in path:
        obj = getattr(obj, p)
    return obj


def _set(msg, path, value):
    obj = msg
    for p in path[:-1]:
        obj = getattr(obj, p)
    setattr(obj, path[-1], float(value))


def _yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class FaultInjector(Node):

    def __init__(self):
        super().__init__('fault_injector')

        self.declare_parameter('scenario_file', '')
        self.declare_parameter('random_seed', 42)
        self.declare_parameter('active_faults_topic', '/fault_injector/active_faults')
        self.declare_parameter('status_rate', 5.0)
        for sensor, (inp, out, frame) in DEFAULT_TOPICS.items():
            self.declare_parameter(f'{sensor}.input_topic', inp)
            self.declare_parameter(f'{sensor}.output_topic', out)
            self.declare_parameter(f'{sensor}.frame_id', frame)
        self.declare_parameter('odom.child_frame_id', 'base_footprint')
        self.declare_parameter('odom.linear_noise_std', 0.02)
        self.declare_parameter('odom.angular_noise_std', 0.03)
        self.declare_parameter('odom.linear_variance', 4.0e-4)
        self.declare_parameter('odom.angular_variance', 9.0e-4)
        self.declare_parameter('odom.integrate_pose', True)
        self.declare_parameter('imu.angular_velocity_variance', 1.0e-4)
        self.declare_parameter('imu.linear_acceleration_variance', 2.5e-3)
        self.declare_parameter('imu.orientation_variance', 1.0e-3)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.rng = random.Random(int(p('random_seed')))
        scenario_file = p('scenario_file')
        self.scenario = Scenario.from_file(scenario_file)
        self.get_logger().info(
            f'scenario "{self.scenario.name}" ({scenario_file or "no file"}): '
            f'{len(self.scenario.faults)} fault(s)')
        for f in self.scenario.faults:
            end = 'end' if math.isinf(f.end) else f'{f.end:.1f}s'
            self.get_logger().info(f'  - {f.name}: {f.sensor}/{f.type} {f.start:.1f}s -> {end}')

        self.frames = {s: p(f'{s}.frame_id') for s in MSG_TYPES}
        self.odom_child_frame = p('odom.child_frame_id')
        self.odom_lin_std = float(p('odom.linear_noise_std'))
        self.odom_ang_std = float(p('odom.angular_noise_std'))
        self.odom_lin_var = float(p('odom.linear_variance'))
        self.odom_ang_var = float(p('odom.angular_variance'))
        self.integrate_pose = bool(p('odom.integrate_pose'))
        self.imu_gyro_var = float(p('imu.angular_velocity_variance'))
        self.imu_acc_var = float(p('imu.linear_acceleration_variance'))
        self.imu_ori_var = float(p('imu.orientation_variance'))

        self.faults = {s: self.scenario.for_sensor(s) for s in MSG_TYPES}
        self.frozen = {}          # fault name -> frozen payload message
        self.active_names = set()
        self.t0 = None
        self.delay_queue = collections.deque()   # (release Time, sensor, msg)
        self.pose = [0.0, 0.0, 0.0]               # x, y, yaw of re-integrated odom
        self.last_odom_time = None

        self.pubs = {}
        self.subs = []
        for sensor, msg_type in MSG_TYPES.items():
            self.pubs[sensor] = self.create_publisher(msg_type, p(f'{sensor}.output_topic'), 10)
            self.subs.append(self.create_subscription(
                msg_type, p(f'{sensor}.input_topic'),
                lambda msg, s=sensor: self._on_msg(s, msg), qos_profile_sensor_data))

        self.status_pub = self.create_publisher(String, p('active_faults_topic'), 10)
        self.create_timer(1.0 / float(p('status_rate')), self._publish_status)
        self.create_timer(0.005, self._flush_delayed)

    # ------------------------------------------------------------------ time
    def _scenario_time(self, now):
        if self.t0 is None:
            if now.nanoseconds == 0:
                return None   # sim clock not running yet
            self.t0 = now
            self.get_logger().info('scenario clock started')
        return (now - self.t0).nanoseconds * 1e-9

    # -------------------------------------------------------------- pipeline
    def _on_msg(self, sensor, msg_in):
        now = self.get_clock().now()
        t = self._scenario_time(now)
        msg = copy.deepcopy(msg_in)
        self._prepare(sensor, msg)

        delay = 0.0
        if t is not None:
            for fault in self.faults[sensor]:
                if not fault.is_active(t):
                    self.frozen.pop(fault.name, None)
                    continue
                ftype = fault.type
                if ftype == 'dropout':
                    if sensor == 'odom':
                        # keep dead reckoning running so motion during the gap is
                        # not lost; only the publish is suppressed
                        self._integrate_odom(msg, now)
                    return
                if ftype == 'freeze':
                    if fault.name not in self.frozen:
                        self.frozen[fault.name] = copy.deepcopy(msg)
                    self._copy_payload(sensor, self.frozen[fault.name], msg)
                elif ftype == 'delay':
                    delay = max(delay, fault.delay)
                elif ftype == 'stamp_offset':
                    stamp = Time.from_msg(msg.header.stamp) - Duration(seconds=fault.offset)
                    if stamp.nanoseconds > 0:
                        msg.header.stamp = stamp.to_msg()
                else:
                    self._apply_field_fault(sensor, msg, fault, t)

        if sensor == 'odom':
            self._integrate_odom(msg, now)

        if delay > 0.0:
            self.delay_queue.append((now + Duration(seconds=delay), sensor, msg))
        else:
            self.pubs[sensor].publish(msg)

    def _prepare(self, sensor, msg):
        msg.header.frame_id = self.frames[sensor]
        if sensor == 'odom':
            msg.child_frame_id = self.odom_child_frame
            tw = msg.twist.twist
            if self.odom_lin_std > 0.0:
                tw.linear.x += self.rng.gauss(0.0, self.odom_lin_std)
            if self.odom_ang_std > 0.0:
                tw.angular.z += self.rng.gauss(0.0, self.odom_ang_std)
            # Non-holonomic base: vy = 0 is a measurement too.
            tw.linear.y = 0.0
            cov = [0.0] * 36
            big = 1.0e3
            cov[0], cov[7], cov[14] = self.odom_lin_var, self.odom_lin_var, big
            cov[21], cov[28], cov[35] = big, big, self.odom_ang_var
            msg.twist.covariance = cov
        elif sensor == 'imu':
            msg.angular_velocity_covariance = [
                self.imu_gyro_var, 0.0, 0.0, 0.0, self.imu_gyro_var, 0.0,
                0.0, 0.0, self.imu_gyro_var]
            msg.linear_acceleration_covariance = [
                self.imu_acc_var, 0.0, 0.0, 0.0, self.imu_acc_var, 0.0,
                0.0, 0.0, self.imu_acc_var]
            msg.orientation_covariance = [
                self.imu_ori_var, 0.0, 0.0, 0.0, self.imu_ori_var, 0.0,
                0.0, 0.0, self.imu_ori_var]

    @staticmethod
    def _copy_payload(sensor, src, dst):
        """Copy the measured data (not the header) from ``src`` into ``dst``."""
        if sensor == 'odom':
            dst.twist.twist = copy.deepcopy(src.twist.twist)
        elif sensor == 'imu':
            dst.orientation = copy.deepcopy(src.orientation)
            dst.angular_velocity = copy.deepcopy(src.angular_velocity)
            dst.linear_acceleration = copy.deepcopy(src.linear_acceleration)
        elif sensor == 'scan':
            dst.ranges = list(src.ranges)
            dst.intensities = list(src.intensities)

    def _apply_field_fault(self, sensor, msg, fault, t):
        if sensor != 'scan':
            path = SENSOR_FIELDS[sensor][fault.field]
            _set(msg, path, fault.field_value(_get(msg, path), t, self.rng))
            return

        rmin, rmax = msg.range_min, msg.range_max
        ranges = list(msg.ranges)
        if fault.type == 'spike':
            if self.rng.random() < fault.probability and ranges:
                n = max(1, int(round(fault.fraction * len(ranges))))
                for i in self.rng.sample(range(len(ranges)), min(n, len(ranges))):
                    ranges[i] = self.rng.uniform(rmin, rmax)
        else:
            for i, r in enumerate(ranges):
                if math.isfinite(r) and rmin <= r <= rmax:
                    ranges[i] = min(max(fault.field_value(r, t, self.rng), rmin), rmax)
        msg.ranges = ranges

    def _integrate_odom(self, msg, now):
        if self.integrate_pose:
            if self.last_odom_time is not None:
                dt = (now - self.last_odom_time).nanoseconds * 1e-9
                dt = min(max(dt, 0.0), 0.5)
                v = msg.twist.twist.linear.x
                w = msg.twist.twist.angular.z
                x, y, yaw = self.pose
                x += v * math.cos(yaw + 0.5 * w * dt) * dt
                y += v * math.sin(yaw + 0.5 * w * dt) * dt
                yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
                self.pose = [x, y, yaw]
            self.last_odom_time = now
            pose = msg.pose.pose
            pose.position.x, pose.position.y, pose.position.z = self.pose[0], self.pose[1], 0.0
            qx, qy, qz, qw = _yaw_to_quat(self.pose[2])
            pose.orientation.x, pose.orientation.y = qx, qy
            pose.orientation.z, pose.orientation.w = qz, qw
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[35] = 1.0e-2
        cov[14] = cov[21] = cov[28] = 1.0e3
        msg.pose.covariance = cov

    def _flush_delayed(self):
        now = self.get_clock().now()
        while self.delay_queue and self.delay_queue[0][0] <= now:
            _, sensor, msg = self.delay_queue.popleft()
            self.pubs[sensor].publish(msg)

    # ---------------------------------------------------------------- labels
    def _publish_status(self):
        now = self.get_clock().now()
        t = None if self.t0 is None else (now - self.t0).nanoseconds * 1e-9
        active = [] if t is None else self.scenario.active(t)
        names = {f.name for f in active}
        for name in sorted(names - self.active_names):
            self.get_logger().warn(f'[t={t:.2f}s] fault STARTED: {name}')
        for name in sorted(self.active_names - names):
            self.get_logger().info(f'[t={t:.2f}s] fault ended: {name}')
        self.active_names = names
        out = String()
        out.data = json.dumps({
            'scenario': self.scenario.name,
            'stamp': now.nanoseconds * 1e-9,
            't': t,
            'active': [f.to_dict() for f in active],
        })
        self.status_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = FaultInjector()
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
