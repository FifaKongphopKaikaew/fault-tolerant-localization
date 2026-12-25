#!/usr/bin/env bash
# Run scenarios N times each, headless, one bag per run:  bags/<set>/<scenario>_runNN
#   bash scripts/run_batch.sh --runs 5 scan_dropout combined
#   bash scripts/run_batch.sh --runs 5 --set baseline --timeout 600 scan_dropout
#   bash scripts/run_batch.sh --runs 5 --set adaptive --fusion adaptive scan_dropout
# --fusion baseline|adaptive|rejection|adaptive_v2 is passed to nav.launch.py (default baseline).
# --route FILE uses another route YAML; a scenario may be a YAML path (run named after the file):
#   bash scripts/run_batch.sh --runs 1 --set heldout_baseline --route R.yaml demo_runs/heldout/*.yaml
# Each run gets its own GZ_PARTITION, refuses to start while any `gz sim` server is
# running, and afterwards kills what is left of its own process group / partition
# (the gz server often survives the launch shutdown).
# A run counts as done when its folder has run_summary.json; done runs are skipped,
# unfinished ones are moved to <set>/_incomplete/ and repeated.
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/.." && pwd)"
RUNS=5; SET=""; TIMEOUT=600; FUSION=baseline; SCEN=(); ROUTE=""
while [ $# -gt 0 ]; do
  case "$1" in
    --route) ROUTE="$(realpath "$2")"; shift 2 ;;
    --runs) RUNS="$2"; shift 2 ;;
    --set) SET="$2"; shift 2 ;;
    --timeout) TIMEOUT="$2"; shift 2 ;;
    --fusion) FUSION="$2"; shift 2 ;;
    -*) echo "unknown option: $1" >&2; exit 1 ;;
    *) SCEN+=("$1"); shift ;;
  esac
done
[ ${#SCEN[@]} -gt 0 ] || { echo "usage: $0 [--runs N] [--set NAME] [--timeout SEC] [--fusion MODE] scenario..." >&2; exit 1; }
case "$FUSION" in baseline|adaptive|rejection|adaptive_v2) ;; *) echo "unknown --fusion: $FUSION" >&2; exit 1 ;; esac
set +u   # ROS setup scripts reference unset variables
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
set -u
OUT="$WS/bags${SET:+/$SET}"; mkdir -p "$OUT/_incomplete"

# gz sim servers (the process renames itself "gz sim ..."; the "ruby gz" wrapper
# is a different process). Optional arg: only those in that GZ_PARTITION.
gz_servers() {
  local pid part
  for pid in $(pgrep -f '^gz sim' 2>/dev/null); do
    if [ -n "${1:-}" ]; then
      part="$(tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | sed -n 's/^GZ_PARTITION=//p')"
      [ "$part" = "$1" ] || continue
    fi
    echo "$pid"
  done
}

ROUTE_ARG=(); [ -n "$ROUTE" ] && ROUTE_ARG=(route_file:="$ROUTE")
for sc in "${SCEN[@]}"; do
  # A scenario may also be a YAML file path; the run is named after the file.
  if [ -f "$sc" ]; then sc="$(realpath "$sc")"; name="$(basename "$sc" .yaml)"; else name="$sc"; fi
  for i in $(seq 1 "$RUNS"); do
    run="$(printf '%s_run%02d' "$name" "$i")"; dir="$OUT/$run"
    if [ -f "$dir/run_summary.json" ]; then echo "[skip] $run"; continue; fi
    # A stale Gazebo server would keep /clock running and publish a second robot
    # into the run (contaminated bags). Refuse to start instead of guessing.
    stale="$(gz_servers | tr '\n' ' ')"
    if [ -n "$stale" ]; then
      echo "ABORT: gz sim server(s) already running (pids: $stale). Stop them first," >&2
      echo "       e.g. kill $stale  (check with: ps -o pid,lstart,cmd -p ${stale// /,})" >&2
      exit 3
    fi
    [ -e "$dir" ] && mv "$dir" "$OUT/_incomplete/${run}_$(date +%H%M%S)"
    echo "[run ] $run (fusion=$FUSION)"
    part="ftl_${run}_$$"
    pgfile="$OUT/_incomplete/${run}.pgid"
    # Own GZ_PARTITION per run: runs cannot see each other's Gazebo.
    # exec'd timeout keeps the wrapper's pid and becomes a process-group leader.
    GZ_PARTITION="$part" bash -c 'echo $$ > "$0"; exec timeout -s INT -k 30 "$@"' \
      "$pgfile" "$TIMEOUT" ros2 launch ftl_bringup nav.launch.py \
      scenario:="$sc" fusion:="$FUSION" run_route:=true record:=true headless:=true \
      use_rviz:=false exit_after_route:=true bag_dir:="$dir" "${ROUTE_ARG[@]}" >"$OUT/_incomplete/${run}.log" 2>&1
    pg="$(cat "$pgfile" 2>/dev/null)"; rm -f "$pgfile"
    # The launch often exits while the gz server survives: kill what is left of
    # this run only (its process group + gz servers in its partition).
    for sig in INT TERM KILL; do
      left="$( { [ -n "$pg" ] && pgrep -g "$pg"; gz_servers "$part"; } 2>/dev/null | sort -u | tr '\n' ' ')"
      [ -n "${left// /}" ] || break
      echo "       cleanup ($sig): leftover processes of this run: $left"
      [ -n "$pg" ] && kill -"$sig" -- "-$pg" 2>/dev/null
      kill -"$sig" $left 2>/dev/null
      for _ in $(seq 1 10); do
        left="$( { [ -n "$pg" ] && pgrep -g "$pg"; gz_servers "$part"; } 2>/dev/null)"
        [ -z "$left" ] && break; sleep 1
      done
    done
    if [ -n "$(gz_servers "$part")" ]; then
      echo "ABORT: could not stop the gz server of $run" >&2; exit 3
    fi
    if [ -f "$dir/run_summary.json" ]; then
      python3 -c "import json,sys; s=json.load(open('$dir/run_summary.json')); print('       success=%s laps=%s/%s missed_first_pass=%s retries=%s sim=%.0fs (route start at sim t=%.0fs)' % (s['success'], s['laps_completed'], s['laps_requested'], s['first_pass_missed_waypoints'], s['retry_attempts'], s['sim_duration'], s['sim_start']))"
      mv "$OUT/_incomplete/${run}.log" "$dir/launch.log"
    else
      echo "       NO summary (timeout or crash) - see $OUT/_incomplete/${run}.log"
    fi
    sleep 3
  done
done
