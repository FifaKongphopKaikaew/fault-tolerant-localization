"""map->odom keeper: publishes the AMCL correction continuously.

Problem: AMCL (Nav2 Jazzy) publishes map->odom only from its laser callback,
stamped scan time + transform_tolerance. When the LiDAR drops out the TF goes
stale, Nav2 fails every goal ("Transform data too old ... map to odom") and
the robot stalls although the EKF (odom->base_footprint) is still fine.

Fix: AMCL runs with ``tf_broadcast: false`` (set by nav.launch.py) and this
node owns map->odom:

* on each /amcl_pose (base_footprint in map at scan time) it looks up
  odom->base_footprint at the same stamp and stores
  map_T_odom = map_T_base * inverse(odom_T_base) -- the same computation AMCL
  does internally;
* while the LiDAR is ERROR in /health_monitor/sensor_health it ignores AMCL
  (``hold_on_scan_error``) and keeps the last good correction;
* a timer re-publishes the stored correction at ``publish_rate`` stamped
  now + ``transform_tolerance``, so Nav2 keeps running on EKF dead reckoning.

v2 (``reinit.enabled: true``, config/adaptive_fusion_v2.yaml; default false =
v1): AMCL is re-initialised on /initialpose from the held estimate once per
LiDAR outage, when the scan comes back (or when the hold ends), see
handover.py. Without it AMCL applies the whole outage's motion in one step and
locks onto a wrong pose that the keeper then accepts.

Status: /adaptive_fusion/map_odom (std_msgs/String JSON, 1 Hz).
"""

import json

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from ftl_adaptive_fusion.handover import ReinitTrigger, held_pose, initial_pose_covariance
from ftl_adaptive_fusion.transforms2d import (MapOdomKeeper, quaternion_from_yaw,
                                              yaw_from_quaternion)


def _yaw(q):
    return yaw_from_quaternion(q.x, q.y, q.z, q.w)


class MapOdomKeeperNode(Node):

    def __init__(self):
        super().__init__('map_odom_keeper')
        dp = self.declare_parameter
        dp('pose_topic', '/amcl_pose')
        dp('health_topic', '/health_monitor/sensor_health')
        dp('map_frame', 'map')
        dp('odom_frame', 'odom')
        dp('base_frame', 'base_footprint')
        dp('publish_rate', 20.0)
        dp('transform_tolerance', 1.0)
        dp('hold_on_scan_error', True)
        dp('pending_timeout', 1.0)
        dp('reinit.enabled', False)          # v2; False = v1 behaviour
        dp('reinit.topic', '/initialpose')
        dp('reinit.scan_topic', '/scan')
        dp('reinit.scan_gap', 1.0)
        dp('reinit.var_xy', 0.01)
        dp('reinit.var_yaw', 0.005)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map_frame, self.odom_frame = p('map_frame'), p('odom_frame')
        self.base_frame = p('base_frame')
        self.tolerance = Duration(seconds=float(p('transform_tolerance')))
        self.hold_enabled = bool(p('hold_on_scan_error'))
        self.pending_timeout = float(p('pending_timeout'))

        self.keeper = MapOdomKeeper()
        self.scan_level = 'OK'
        self.pending = []           # AMCL poses waiting for the odom TF at their stamp
        self.holding = False

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        # AMCL publishes amcl_pose reliable + transient_local (depth 1)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, p('pose_topic'), self._on_pose, qos)
        self.create_subscription(String, p('health_topic'), self._on_health, 10)
        self.status_pub = self.create_publisher(String, '/adaptive_fusion/map_odom', 10)
        self.create_timer(1.0 / float(p('publish_rate')), self._tick)
        self.create_timer(1.0, self._status)

        self.reinit = None
        if bool(p('reinit.enabled')):
            self.reinit = ReinitTrigger(float(p('reinit.scan_gap')))
            self.reinit_cov = initial_pose_covariance(float(p('reinit.var_xy')),
                                                      float(p('reinit.var_yaw')))
            self.reinit_pub = self.create_publisher(PoseWithCovarianceStamped,
                                                    p('reinit.topic'), 10)
            self.create_subscription(LaserScan, p('reinit.scan_topic'), self._on_scan,
                                     qos_profile_sensor_data)
            self.last_reinit = None

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_health(self, msg):
        try:
            self.scan_level = json.loads(msg.data)['sensors'].get('scan', {}).get('level', 'OK')
        except (ValueError, KeyError):
            return
        holding = self.hold_enabled and self.scan_level == 'ERROR'
        if holding != self.holding:
            self.get_logger().warn(
                f'[{self._now():.2f}s] LiDAR ERROR: holding last map->odom, '
                'Nav2 runs on EKF dead reckoning' if holding else
                f'[{self._now():.2f}s] LiDAR back: accepting AMCL corrections again')
            self.holding = holding
        if self.reinit is not None and self.reinit.on_hold(holding, self._now()):
            self._publish_reinit('LiDAR hold released')

    def _on_scan(self, msg):
        if self.reinit.on_scan(self._now()):
            self._publish_reinit('LiDAR back after a gap')

    def _publish_reinit(self, why):
        """Re-initialise AMCL at the held estimate (map->odom kept * odom->base now)."""
        if self.keeper.map_T_odom is None:
            return
        try:
            tf = self.buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException as e:
            self.get_logger().warn(f'AMCL re-init skipped, no odom TF: {e}')
            return
        tr = tf.transform
        x, y, yaw = held_pose(self.keeper.map_T_odom,
                              (tr.translation.x, tr.translation.y, _yaw(tr.rotation)))
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = tf.header.stamp
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = qx, qy, qz, qw
        msg.pose.covariance = list(self.reinit_cov)
        self.reinit_pub.publish(msg)
        self.last_reinit = (self._now(), x, y, yaw)
        self.get_logger().warn(f'[{self._now():.2f}s] {why}: AMCL re-initialised at the held '
                               f'estimate ({x:.2f}, {y:.2f}, {yaw:.2f})')

    def _on_pose(self, msg):
        self.pending.append(msg)

    def _process_pending(self):
        keep = []
        now = self.get_clock().now()
        for msg in self.pending:
            stamp = Time.from_msg(msg.header.stamp)
            try:
                tf = self.buffer.lookup_transform(self.odom_frame, self.base_frame, stamp)
            except TransformException:
                if (now - stamp).nanoseconds * 1e-9 < self.pending_timeout:
                    keep.append(msg)
                    continue
                # Never drop a pose: AMCL only publishes when the robot moves,
                # so losing the first one (start-up, TF buffer still empty)
                # would leave Nav2 without map->odom forever. Fall back to the
                # latest odometry pose (exact while the robot stands still).
                try:
                    tf = self.buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
                except TransformException:
                    keep.append(msg)    # no odom TF at all yet: retry later
                    continue
                self.get_logger().warn('no odom TF at the AMCL pose stamp: used the latest '
                                       'odom->base TF instead', throttle_duration_sec=5.0)
            pose = msg.pose.pose
            map_T_base = (pose.position.x, pose.position.y, _yaw(pose.orientation))
            tr = tf.transform
            odom_T_base = (tr.translation.x, tr.translation.y, _yaw(tr.rotation))
            first = self.keeper.map_T_odom is None
            self.keeper.update(map_T_base, odom_T_base, stamp.nanoseconds * 1e-9,
                               hold=self.holding)
            if first:
                self.get_logger().info(f'first map->odom from AMCL: {self.keeper.map_T_odom}')
        self.pending = keep[-10:]

    def _tick(self):
        if self.get_clock().now().nanoseconds == 0:
            return
        if self.pending:
            self._process_pending()
        if self.keeper.map_T_odom is None:
            return          # like AMCL: no map->odom before the first pose estimate
        x, y, yaw = self.keeper.map_T_odom
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + self.tolerance).to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.broadcaster.sendTransform(t)

    def _status(self):
        t = self._now()
        k = self.keeper
        out = String()
        status = {
            'stamp': t, 'holding': self.holding, 'scan_level': self.scan_level,
            'map_T_odom': k.map_T_odom, 'correction_age': k.correction_age(t),
            'updates': k.updates, 'ignored': k.ignored,
        }
        if self.reinit is not None:
            status['reinits'] = self.reinit.reinits
            status['last_reinit'] = self.last_reinit
        out.data = json.dumps(status)
        self.status_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MapOdomKeeperNode()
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
