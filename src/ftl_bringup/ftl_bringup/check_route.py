"""Check that every route waypoint lies in free, mapped space with clearance.

    ros2 run ftl_bringup check_route
    ros2 run ftl_bringup check_route --map path/to/map.yaml --route path/to/route.yaml \\
        --spawn -2.0 -0.5 0.0 --clearance 0.25 --png route_check.png

Also works without ROS:  python3 -m ftl_bringup.check_route --map ... --route ...
Exit code 0 = all waypoints OK, 1 = problem found.
"""

import argparse
import os
import sys

import yaml

from ftl_bringup.frames import route_poses_in_map
from ftl_bringup.occupancy import OccupancyMap, render_route_png


def _share():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('ftl_bringup')
    except Exception:  # noqa: BLE001 - running outside a ROS environment
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


def main(argv=None):
    share = _share()
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', default=os.path.join(share, 'maps', 'tb3_world.yaml'))
    ap.add_argument('--route', default=os.path.join(share, 'config', 'routes',
                                                    'tb3_world_loop.yaml'))
    ap.add_argument('--spawn', nargs=3, type=float, default=[-2.0, -0.5, 0.0],
                    metavar=('X', 'Y', 'YAW'), help='spawn pose in world (= map origin)')
    ap.add_argument('--clearance', type=float, default=0.25,
                    help='required free radius around each waypoint [m] '
                         '(TB3 burger radius ~0.105 m + margin)')
    ap.add_argument('--png', default='route_check.png', help='output image ("" to skip)')
    args = ap.parse_args(argv)

    if not os.path.isfile(args.map):
        print(f'[check_route] map not found: {args.map}\n'
              '  Build it first: ros2 launch ftl_bringup mapping.launch.py, '
              'then bash scripts/save_map.sh')
        return 1
    omap = OccupancyMap(args.map)
    with open(args.route, 'r', encoding='utf-8') as f:
        route = (yaml.safe_load(f) or {}).get('route', {})
    poses = route_poses_in_map(route, *args.spawn)

    x0, y0, x1, y1 = omap.bounds()
    print(f'[check_route] map {omap.width}x{omap.height} @ {omap.resolution} m, '
          f'covers x [{x0:.2f}, {x1:.2f}] y [{y0:.2f}, {y1:.2f}] (map frame)')
    print(f'[check_route] route frame: {route.get("frame_id", "world")}, '
          f'spawn (map origin) in world: {args.spawn}')

    all_ok = True
    flags = []
    start_problem = omap.clearance_problem(0.0, 0.0, args.clearance)
    print(f'  start  map ( 0.00,  0.00)  {"OK" if not start_problem else "FAIL: " + start_problem}')
    if start_problem:
        all_ok = False
    raw = route.get('waypoints') or []
    for i, ((x, y, _), w) in enumerate(zip(poses, raw), start=1):
        problem = omap.clearance_problem(x, y, args.clearance)
        flags.append(problem is None)
        all_ok &= problem is None
        print(f'  wp {i:<3} map ({x:5.2f}, {y:5.2f})  route ({float(w["x"]):5.2f}, '
              f'{float(w["y"]):5.2f})  {"OK" if problem is None else "FAIL: " + problem}')

    if args.png:
        render_route_png(omap, poses, flags, args.png)
        print(f'[check_route] wrote {os.path.abspath(args.png)} '
              '(blue = start, green = OK, red = problem)')
    print('[check_route] ' + ('ALL OK' if all_ok else
                              'PROBLEMS FOUND - move the red waypoints into free space'))
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())
