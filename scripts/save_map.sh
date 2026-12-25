#!/usr/bin/env bash
# Save the slam_toolbox map (mapping.launch.py must be running), rebuild
# ftl_bringup so nav.launch.py finds it, and check the test route against it.
#   bash scripts/save_map.sh [name]        # default name: tb3_world
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/_common.sh"
WS="$(cd "$HERE/.." && pwd)"
NAME="${1:-tb3_world}"
MAPDIR="$WS/src/ftl_bringup/maps"
source_ros; source_ws "$WS"
info "saving /map -> $MAPDIR/$NAME.{yaml,pgm}"
ros2 run nav2_map_server map_saver_cli -f "$MAPDIR/$NAME" --ros-args -p save_map_timeout:=10.0
[ -f "$MAPDIR/$NAME.yaml" ] || die "map_saver_cli did not write $MAPDIR/$NAME.yaml (is mapping.launch.py running?)"
cd "$WS" && colcon build --symlink-install --packages-select ftl_bringup
source_ws "$WS"
info "checking the test route against the new map"
ros2 run ftl_bringup check_route --map "$MAPDIR/$NAME.yaml" --png "$WS/route_check.png" || \
  warn "some waypoints are not in free space: edit config/routes/tb3_world_loop.yaml (see $WS/route_check.png)"
SRC="$(cat "$WS/.ftl_source" 2>/dev/null || true)"
if [ -n "$SRC" ] && [ -d "$SRC/src/ftl_bringup" ]; then
  mkdir -p "$SRC/src/ftl_bringup/maps"
  cp "$MAPDIR/$NAME.yaml" "$MAPDIR/$NAME.pgm" "$SRC/src/ftl_bringup/maps/" && \
    info "also copied the map back to $SRC/src/ftl_bringup/maps/"
fi
