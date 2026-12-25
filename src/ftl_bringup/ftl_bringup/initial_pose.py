"""Publish the AMCL initial pose once AMCL is listening.

The map frame starts at the robot's spawn pose (see frames.py), so the initial
pose is the map origin (0, 0, 0) unless told otherwise.
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class InitialPose(Node):

    def __init__(self):
        super().__init__('ftl_initial_pose')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('repeat', 3)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.sent = 0
        self.timer = self.create_timer(1.0, self._tick)

    def _tick(self):
        if self.get_clock().now().nanoseconds == 0 or self.pub.get_subscription_count() == 0:
            return  # wait for sim time and for AMCL
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = p('frame_id')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(p('x'))
        msg.pose.pose.position.y = float(p('y'))
        yaw = float(p('yaw'))
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05
        cov[35] = 0.03
        msg.pose.covariance = cov
        self.pub.publish(msg)
        self.sent += 1
        self.get_logger().info(f'initial pose sent ({self.sent}/{p("repeat")})')
        if self.sent >= int(p('repeat')):
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = InitialPose()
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
