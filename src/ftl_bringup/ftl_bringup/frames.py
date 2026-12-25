"""World <-> map frame conversion (no ROS dependency, unit tested).

Convention used in this project
-------------------------------
* ``world``  - Gazebo's fixed frame. Ground truth (/ground_truth/odom) is in it.
* ``map``    - frame of the map built with slam_toolbox (mapping.launch.py).
  slam_toolbox starts the map frame where the robot is when mapping starts,
  so as long as the map is built from the same spawn pose used in the
  experiments:  map origin == spawn pose in world.
* ``odom``   - EKF frame, also starts at the spawn pose.

Consequences:
* AMCL initial pose is always (0, 0, 0) in ``map``.
* Waypoints are written in ``world`` coordinates (easy to read off Gazebo)
  and converted here before being sent to Nav2.
* For evaluation, ground truth is converted world -> map with the same pose.
"""

import math


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def world_to_map(x, y, yaw, spawn_x, spawn_y, spawn_yaw):
    """Pose in world -> pose in map, where map origin = spawn pose in world."""
    dx, dy = x - spawn_x, y - spawn_y
    c, s = math.cos(spawn_yaw), math.sin(spawn_yaw)
    return (c * dx + s * dy, -s * dx + c * dy, normalize_angle(yaw - spawn_yaw))


def map_to_world(x, y, yaw, spawn_x, spawn_y, spawn_yaw):
    """Inverse of :func:`world_to_map`."""
    c, s = math.cos(spawn_yaw), math.sin(spawn_yaw)
    return (spawn_x + c * x - s * y, spawn_y + s * x + c * y,
            normalize_angle(yaw + spawn_yaw))


def route_poses_in_map(route, spawn_x, spawn_y, spawn_yaw):
    """Return the route waypoints as (x, y, yaw) tuples in the map frame.

    ``route`` is the ``route:`` mapping of a route YAML. Its ``frame_id`` may be
    ``world`` (converted) or ``map`` (used as is).
    """
    frame = route.get('frame_id', 'world')
    if frame not in ('world', 'map'):
        raise ValueError(f"route frame_id must be 'world' or 'map', got '{frame}'")
    out = []
    for i, w in enumerate(route.get('waypoints') or []):
        try:
            x, y, yaw = float(w['x']), float(w['y']), float(w.get('yaw', 0.0))
        except (KeyError, TypeError, ValueError) as e:
            raise ValueError(f'waypoint #{i} needs numeric x, y (and optional yaw): {w}') from e
        if frame == 'world':
            x, y, yaw = world_to_map(x, y, yaw, spawn_x, spawn_y, spawn_yaw)
        out.append((x, y, yaw))
    if not out:
        raise ValueError('route has no waypoints')
    return out
