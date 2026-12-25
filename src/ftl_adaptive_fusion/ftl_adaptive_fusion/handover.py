"""LiDAR-outage handover for the map->odom keeper (v2). ROS-free.

Why (analysis/adaptive_v2/diagnosis.md): while the LiDAR is out the keeper
holds map->odom and the robot keeps driving on EKF dead reckoning, which stays
accurate (~0.04 m after a 10 s outage). AMCL, however, gets no laser callback
during the outage; at the first scan afterwards it applies the whole
accumulated odometry motion (~2 m, ~2.7 rad) in one motion-model step, whose
noise scales with the motion, and the particle cloud locks onto a wrong pose
(0.4 m error that persists). The keeper then accepted that pose.

Fix: re-initialise AMCL (``/initialpose``) from the held estimate
map_T_base = map_T_odom(held) * odom_T_base(now) once per outage:

* as soon as the scan comes back after a gap of at least ``scan_gap`` s
  (before AMCL's broken pose can be accepted: the keeper still holds until the
  health monitor clears the LiDAR), or
* when the hold ends without such a gap (e.g. the LiDAR was ERROR for another
  reason while still publishing), so AMCL restarts from the held estimate.

All times are float seconds (sim time).
"""

from ftl_adaptive_fusion.transforms2d import compose


def held_pose(map_T_odom, odom_T_base):
    """Pose of the base in the map from the held correction and the odometry."""
    return compose(map_T_odom, odom_T_base)


class ReinitTrigger:
    """Decides when to re-initialise the localizer after a LiDAR outage."""

    def __init__(self, scan_gap=1.0):
        self.scan_gap = float(scan_gap)
        self.holding = False
        self.done = True           # nothing to do until a hold starts
        self.last_scan = None
        self.reinits = 0

    def on_hold(self, holding, t):
        """Feed the keeper's hold flag; True -> re-initialise now (hold released)."""
        fire = False
        if holding and not self.holding:
            self.done = False
        elif not holding and self.holding and not self.done:
            self.done = True
            fire = True
        self.holding = bool(holding)
        if fire:
            self.reinits += 1
        return fire

    def on_scan(self, t):
        """Feed each scan arrival; True -> re-initialise now (scan back after a gap)."""
        gap = 0.0 if self.last_scan is None else t - self.last_scan
        self.last_scan = t
        if self.holding and not self.done and gap >= self.scan_gap:
            self.done = True
            self.reinits += 1
            return True
        return False


def initial_pose_covariance(var_xy, var_yaw):
    """6x6 row-major covariance (x, y, z, roll, pitch, yaw) for /initialpose."""
    cov = [0.0] * 36
    cov[0] = cov[7] = float(var_xy)
    cov[35] = float(var_yaw)
    return cov
