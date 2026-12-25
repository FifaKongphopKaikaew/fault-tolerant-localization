import math
import os

import pytest
import yaml

from ftl_bringup.check_route import main as check_route_main
from ftl_bringup.frames import map_to_world, route_poses_in_map, world_to_map
from ftl_bringup.occupancy import FREE, OCCUPIED, UNKNOWN, OccupancyMap

SPAWN = (-2.0, -0.5, 0.0)
ROUTE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'routes',
                     'tb3_world_loop.yaml')


def test_spawn_is_map_origin():
    assert world_to_map(-2.0, -0.5, 0.0, *SPAWN) == pytest.approx((0.0, 0.0, 0.0))


@pytest.mark.parametrize('spawn_yaw', [0.0, 0.7, -2.5, math.pi])
def test_round_trip(spawn_yaw):
    spawn = (1.0, -3.0, spawn_yaw)
    for x, y, yaw in [(0.0, 0.0, 0.0), (2.5, -1.2, 1.0), (-4.0, 3.0, -3.0)]:
        back = map_to_world(*world_to_map(x, y, yaw, *spawn), *spawn)
        assert back[0] == pytest.approx(x)
        assert back[1] == pytest.approx(y)
        assert math.cos(back[2] - yaw) == pytest.approx(1.0)


def test_rotated_spawn():
    # robot spawned facing +y: a point 1 m ahead in world (+y) is +x in map
    assert world_to_map(0.0, 1.0, math.pi / 2, 0.0, 0.0, math.pi / 2) == \
        pytest.approx((1.0, 0.0, 0.0))


def test_route_conversion_and_validation():
    route = {'frame_id': 'world', 'waypoints': [{'x': -1.0, 'y': 0.5}]}
    assert route_poses_in_map(route, *SPAWN) == [pytest.approx((1.0, 1.0, 0.0))]
    assert route_poses_in_map({'frame_id': 'map', 'waypoints': [{'x': 1, 'y': 2}]},
                              *SPAWN) == [(1.0, 2.0, 0.0)]
    with pytest.raises(ValueError):
        route_poses_in_map({'frame_id': 'odom', 'waypoints': [{'x': 0, 'y': 0}]}, *SPAWN)
    with pytest.raises(ValueError):
        route_poses_in_map({'waypoints': []}, *SPAWN)


def make_tb3_like_map(tmp_path, half_size=2.3, res=0.05, unknown_border=0.3):
    """Square room (walls at +-half_size in world), 3x3 pillars r=0.15 on a
    1.1 m grid, mapped from SPAWN like slam_toolbox would (map origin = spawn)."""
    ext = half_size + unknown_border
    # image covers world [-ext, ext]^2; map frame = world - spawn
    origin_world = (-ext, -ext)
    origin_map = world_to_map(origin_world[0], origin_world[1], 0.0, *SPAWN)
    n = int(round(2 * ext / res))
    pixels = bytearray()
    for row in range(n):
        y = ext - (row + 0.5) * res
        for col in range(n):
            x = -ext + (col + 0.5) * res
            if abs(x) > half_size or abs(y) > half_size:
                v = 205 if (abs(x) > half_size + 0.1 or abs(y) > half_size + 0.1) else 0
            elif any(math.hypot(x - px, y - py) < 0.15
                     for px in (-1.1, 0.0, 1.1) for py in (-1.1, 0.0, 1.1)):
                v = 0
            else:
                v = 254
            pixels.append(v)
    pgm = tmp_path / 'm.pgm'
    pgm.write_bytes(b'P5\n# test\n%d %d\n255\n' % (n, n) + bytes(pixels))
    meta = {'image': 'm.pgm', 'resolution': res, 'origin': [origin_map[0], origin_map[1], 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}
    path = tmp_path / 'm.yaml'
    path.write_text(yaml.safe_dump(meta))
    return str(path)


def test_occupancy_lookup(tmp_path):
    omap = OccupancyMap(make_tb3_like_map(tmp_path))
    # pillar at world (0, 0) -> map (2.0, 0.5)
    assert omap.cell(*omap.world_to_cell(2.0, 0.5)) == OCCUPIED
    # spawn point is free
    assert omap.cell(*omap.world_to_cell(0.0, 0.0)) == FREE
    # far outside the image
    assert omap.cell(*omap.world_to_cell(50.0, 50.0)) == UNKNOWN
    assert omap.clearance_problem(0.0, 0.0, 0.25) is None
    assert 'obstacle' in omap.clearance_problem(2.0, 0.5, 0.25)


def test_shipped_route_fits_tb3_like_map(tmp_path):
    m = make_tb3_like_map(tmp_path)
    png = tmp_path / 'r.png'
    assert check_route_main(['--map', m, '--route', ROUTE, '--png', str(png)]) == 0
    assert png.read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'


def test_bad_waypoint_detected(tmp_path):
    m = make_tb3_like_map(tmp_path)
    bad = tmp_path / 'bad.yaml'
    bad.write_text(yaml.safe_dump({'route': {'frame_id': 'world', 'waypoints': [
        {'x': 1.1, 'y': 1.1}]}}))   # on a pillar
    assert check_route_main(['--map', m, '--route', str(bad), '--png', '']) == 1


def test_missing_map_message(tmp_path, capsys):
    assert check_route_main(['--map', str(tmp_path / 'nope.yaml'), '--route', ROUTE]) == 1
    assert 'mapping.launch.py' in capsys.readouterr().out
