"""Drive a fixed waypoint route with Nav2 so every experiment is repeatable.

    ros2 run ftl_bringup route_runner --ros-args -p route_file:=<path> -p use_sim_time:=true

(nav.launch.py starts it for you with run_route:=true.)
"""

import json
import math
import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from ftl_bringup.frames import route_poses_in_map
from ftl_bringup.run_summary import build_summary, remaining_after_attempt


def _pose(nav, frame_id, x, y, yaw):
    ps = PoseStamped()
    ps.header.frame_id = frame_id
    ps.header.stamp = nav.get_clock().now().to_msg()
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.orientation.z = math.sin(float(yaw) / 2.0)
    ps.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return ps


def main(args=None):
    rclpy.init(args=args)
    nav = BasicNavigator(node_name='ftl_route_runner')
    nav.declare_parameter('route_file', '')
    nav.declare_parameter('spawn_x', -2.0)
    nav.declare_parameter('spawn_y', -0.5)
    nav.declare_parameter('spawn_yaw', 0.0)
    nav.declare_parameter('bag_dir', '')           # run_summary.json is written here
    nav.declare_parameter('max_retries', 3)        # retries of missed waypoints per lap
    nav.declare_parameter('retry_wait', 5.0)       # sim seconds between retries
    nav.declare_parameter('max_duration', 400.0)   # sim seconds, then the run is aborted
    route_file = nav.get_parameter('route_file').value
    if not route_file:
        nav.get_logger().error('parameter route_file is required')
        sys.exit(1)
    with open(route_file, 'r', encoding='utf-8') as f:
        route = (yaml.safe_load(f) or {}).get('route', {})
    laps = int(route.get('laps', 1))
    spawn = [float(nav.get_parameter(n).value) for n in ('spawn_x', 'spawn_y', 'spawn_yaw')]
    waypoints = route_poses_in_map(route, *spawn)
    for i, (x, y, yaw) in enumerate(waypoints):
        nav.get_logger().info(f'waypoint {i + 1} in map frame: x={x:.2f} y={y:.2f} yaw={yaw:.2f}')

    # The map frame starts at the spawn pose (see frames.py), so the robot
    # starts at the map origin. BasicNavigator re-publishes this initial pose
    # until AMCL accepts one.
    nav.setInitialPose(_pose(nav, 'map', 0.0, 0.0, 0.0))
    nav.waitUntilNav2Active()

    bag_dir = nav.get_parameter('bag_dir').value
    max_retries = int(nav.get_parameter('max_retries').value)
    retry_wait = float(nav.get_parameter('retry_wait').value)
    max_duration = float(nav.get_parameter('max_duration').value)

    def now():
        return nav.get_clock().now().nanoseconds * 1e-9

    def wait_sim(seconds):
        until = now() + seconds
        while rclpy.ok() and now() < until:
            rclpy.spin_once(nav, timeout_sec=0.1)

    t0 = now()
    attempts = []
    abort_reason = ''
    for lap in range(1, laps + 1):
        pending = list(range(len(waypoints)))
        attempt = 0
        while pending and not abort_reason:
            attempt += 1
            poses = [_pose(nav, 'map', *waypoints[i]) for i in pending]
            nav.get_logger().info(
                f'lap {lap}/{laps} attempt {attempt}: {len(poses)} waypoints')
            t_a = now()
            nav.followWaypoints(poses)
            while not nav.isTaskComplete():
                fb = nav.getFeedback()
                if fb is not None:
                    nav.get_logger().info(f'  waypoint {fb.current_waypoint + 1}/{len(poses)}',
                                          throttle_duration_sec=5.0)
                if now() - t0 > max_duration:
                    nav.cancelTask()
                    abort_reason = f'max_duration {max_duration:.0f}s exceeded'
                    break
            succeeded = (not abort_reason) and nav.getResult() == TaskResult.SUCCEEDED
            missed_goal = []
            if succeeded:
                res = nav.result_future.result().result
                missed_goal = [m.index for m in res.missed_waypoints]
            pending = remaining_after_attempt(pending, missed_goal, succeeded)
            attempts.append({'lap': lap, 'attempt': attempt, 'sent': len(poses),
                             'missed': [i + 1 for i in pending],
                             't_start': round(t_a, 3), 't_end': round(now(), 3)})
            if pending:
                nav.get_logger().warn(
                    f'lap {lap}: missed waypoints {[i + 1 for i in pending]}')
                if attempt > max_retries:
                    break
                wait_sim(retry_wait)
        if pending or abort_reason:
            break
        nav.get_logger().info(f'lap {lap} done')

    summary = build_summary(laps, attempts, t0, now(), abort_reason)
    if bag_dir:
        os.makedirs(bag_dir, exist_ok=True)
        with open(os.path.join(bag_dir, 'run_summary.json'), 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2)
    exit_code = 0 if summary['success'] else 2
    nav.get_logger().info('route finished' if exit_code == 0 else
                          f'route FAILED: {summary["laps_completed"]}/{laps} laps '
                          f'{abort_reason}')
    nav.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
