#!/usr/bin/env bash
# Demo / screen-recording run: Gazebo GUI + RViz, drives the test route once, no rosbag.
#
#   bash scripts/demo.sh [--scenario NAME] [--fusion MODE] [--graph] [--events]
#                        [--timeline] [--plot] [--headless] [--auto-exit]
#
#   --scenario   fault scenario (default imu_gyro_bias); see config/scenarios/
#   --fusion     baseline | adaptive | adaptive_v2 | rejection (default adaptive_v2)
#   --graph      also open rqt_graph (after Nav2 is up)
#   --events     print raw health_monitor and adaptive_supervisor events (JSON) in this terminal
#   --timeline   print a readable fault / detection / state timeline (scripts/demo_monitor.py)
#   --plot       open a live graph: yaw rates, sensor health, system state (scripts/health_plot.py)
#   --headless   no Gazebo GUI and no RViz (for checking the script, not for the demo)
#   --auto-exit  shut everything down 10 s after the route finishes
#
# Ctrl+C stops everything, including the gz sim server (which survives launch shutdown).
set -eo pipefail

SCENARIO=imu_gyro_bias
FUSION=adaptive_v2
GRAPH=0
EVENTS=0
TIMELINE=0
PLOT=0
HEADLESS=false
AUTOEXIT=false
while [ $# -gt 0 ]; do
  case "$1" in
    --scenario) SCENARIO="$2"; shift 2 ;;
    --fusion)   FUSION="$2"; shift 2 ;;
    --graph)    GRAPH=1; shift ;;
    --events)   EVENTS=1; shift ;;
    --timeline) TIMELINE=1; shift ;;
    --plot)     PLOT=1; shift ;;
    --headless) HEADLESS=true; shift ;;
    --auto-exit) AUTOEXIT=true; shift ;;
    -h|--help)  sed -n '2,17p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1"; exit 1 ;;
  esac
done

WS="$(cd "$(dirname "$0")/.." && pwd)"
[ -f "$WS/src/ftl_bringup/config/scenarios/$SCENARIO.yaml" ] || {
  echo "no such scenario: $SCENARIO"; ls "$WS/src/ftl_bringup/config/scenarios"; exit 1; }

# A leftover simulator would mix a second robot into this run.
if pgrep -f "[g]z sim" >/dev/null; then
  echo "A gz sim process is still running. Stop it first (Ctrl+C its launch, then: pkill -f 'gz sim')."
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u
export GZ_PARTITION="demo_$$"

PIDS=()
cleanup() {
  trap - INT TERM EXIT
  echo; echo "[demo] stopping..."
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null || true; done
  pkill -P $$ 2>/dev/null || true         # leftover echo/grep/sed pipelines
  sleep 1
  for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null || true; done
  pkill -f "[g]z sim" 2>/dev/null || true   # safe: we refused to start if any gz was running
  echo "[demo] done"
}
trap cleanup INT TERM EXIT

echo "[demo] scenario=$SCENARIO fusion=$FUSION (fault starts at t=20 s sim time)"
ros2 launch ftl_bringup nav.launch.py \
  scenario:="$SCENARIO" fusion:="$FUSION" \
  headless:="$HEADLESS" use_rviz:="$([ "$HEADLESS" = true ] && echo false || echo true)" \
  run_route:=true exit_after_route:="$AUTOEXIT" record:=false &
PIDS+=($!)

if [ $GRAPH -eq 1 ] || [ $EVENTS -eq 1 ]; then
  echo "[demo] waiting for Nav2 (bt_navigator)..."
  until ros2 node list 2>/dev/null | grep -q '^/bt_navigator$'; do sleep 2; done
fi
if [ $GRAPH -eq 1 ]; then
  ros2 run rqt_graph rqt_graph >/dev/null 2>&1 &
  PIDS+=($!)
fi
if [ $PLOT -eq 1 ]; then
  # PLOT_SAVE=file.png (and MPLBACKEND=Agg) saves the final figure, e.g. for headless checks
  python3 "$WS/scripts/health_plot.py" live --title "$SCENARIO / $FUSION" \
    ${PLOT_SAVE:+--save "$PLOT_SAVE"} &
  PIDS+=($!)
fi
if [ $TIMELINE -eq 1 ]; then
  python3 "$WS/scripts/demo_monitor.py" &
  PIDS+=($!)
fi
if [ $EVENTS -eq 1 ]; then
  # events only (state changes), not the 10 Hz state topic: that would flood the terminal
  ros2 topic echo --field data /health_monitor/events 2>/dev/null \
    | grep --line-buffered -v '^---$' | sed -u 's/^/[health] /' &
  PIDS+=($!)
  ros2 topic echo --field data /adaptive_fusion/events 2>/dev/null \
    | grep --line-buffered -v '^---$' | sed -u 's/^/[state]  /' &
  PIDS+=($!)
fi

wait "${PIDS[0]}" || true   # launch exits non-zero on shutdown noise; not an error here
