"""Planar rigid transforms (x, y, yaw) for the map->odom keeper. ROS-free.

A pose/transform ``a_T_b`` is a tuple (x, y, yaw): frame b expressed in frame a.
"""

import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a_T_b, b_T_c):
    """a_T_c = a_T_b * b_T_c."""
    x, y, th = a_T_b
    bx, by, bth = b_T_c
    c, s = math.cos(th), math.sin(th)
    return (x + c * bx - s * by, y + s * bx + c * by, wrap(th + bth))


def inverse(a_T_b):
    """b_T_a."""
    x, y, th = a_T_b
    c, s = math.cos(th), math.sin(th)
    return (-(c * x + s * y), -(-s * x + c * y), wrap(-th))


def map_to_odom(map_T_base, odom_T_base):
    """map_T_odom from the localizer pose and the odometry pose at the same time."""
    return compose(map_T_base, inverse(odom_T_base))


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw):
    """(x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MapOdomKeeper:
    """Holds the last good map->odom correction.

    ``update`` is called with each localizer (AMCL) pose and the odometry pose
    at the same stamp. While the LiDAR is unhealthy (``hold`` True) new
    localizer poses are ignored, and the last correction is kept so the robot
    continues on EKF dead reckoning.
    """

    def __init__(self):
        self.map_T_odom = None
        self.last_update = None
        self.updates = 0
        self.ignored = 0

    def update(self, map_T_base, odom_T_base, t, hold=False):
        if hold and self.map_T_odom is not None:
            self.ignored += 1
            return False
        self.map_T_odom = map_to_odom(map_T_base, odom_T_base)
        self.last_update = t
        self.updates += 1
        return True

    def correction_age(self, t):
        return None if self.last_update is None else t - self.last_update
