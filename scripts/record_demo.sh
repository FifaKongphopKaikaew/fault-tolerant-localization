#!/usr/bin/env bash
# Record a demo video of one run: the whole desktop (Gazebo, RViz, live plot) plus a
# visible terminal that types the launch command and then shows the fault/detection
# timeline (scripts/demo_monitor.py). No rosbag is written.
#
#   bash scripts/record_demo.sh --fusion adaptive_v2 \
#        --scenario-file demo_runs/gyro/scenario.yaml \
#        --route src/ftl_bringup/config/routes/tb3_world_cross.yaml \
#        --out videos/gyro_adaptive_v2.mp4 [--max 240]
#
# --max      wall-clock seconds before the run is stopped (baseline may never finish)
# --bag-dir  also record a rosbag there (for scripts/evaluate.py against ground truth)
# Output: <out>.mp4, <out>.launch.log, <out>.png (final live plot).
set -uo pipefail

FUSION=adaptive_v2; SCEN=""; ROUTE=""; OUT=""; MAX=240; BAGDIR=""
while [ $# -gt 0 ]; do
  case "$1" in
    --bag-dir) BAGDIR="$2"; shift 2 ;;
    --fusion) FUSION="$2"; shift 2 ;;
    --scenario-file) SCEN="$2"; shift 2 ;;
    --route) ROUTE="$2"; shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    --max) MAX="$2"; shift 2 ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 1 ;;
  esac
done
[ -n "$SCEN" ] && [ -n "$ROUTE" ] && [ -n "$OUT" ] || { sed -n '2,13p' "$0"; exit 1; }

WS="$(cd "$(dirname "$0")/.." && pwd)"
SCEN="$(realpath "$SCEN")"; ROUTE="$(realpath "$ROUTE")"
mkdir -p "$(dirname "$OUT")"; OUT="$(realpath -m "$OUT")"; BASE="${OUT%.mp4}"
LOG="$BASE.launch.log"; INNER="$BASE.inner.sh"
REC="record:=false"
if [ -n "$BAGDIR" ]; then
  mkdir -p "$(dirname "$BAGDIR")"; BAGDIR="$(realpath -m "$BAGDIR")"
  [ -e "$BAGDIR" ] && { echo "bag dir exists: $BAGDIR" >&2; exit 1; }
  REC="record:=true bag_dir:=$BAGDIR"
fi

if pgrep -f "[g]z sim" >/dev/null; then
  echo "A gz sim process is still running; stop it first (pkill -f 'gz sim')." >&2; exit 1
fi

# Record the primary monitor only (other monitors may show private windows).
# xrandr line: "HDMI-0 connected primary 1920x1080+0+0 ..."
GEOM="$(xrandr | awk '/ connected primary /{print $4; exit}')"
[ -n "$GEOM" ] || GEOM="1920x1080+0+0"
SIZE="${GEOM%%+*}"; OFFS="${GEOM#*+}"; OFFS="${OFFS/+/,}"

cat > "$INNER" <<EOF
#!/usr/bin/env bash
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export GZ_PARTITION="rec_\$\$"
cd "$WS"
python3 scripts/place_windows.py --repeat 100 >/dev/null 2>&1 &
CMD="ros2 launch ftl_bringup nav.launch.py fusion:=$FUSION scenario:=$SCEN route_file:=$ROUTE run_route:=true exit_after_route:=true $REC"
sleep 3
echo -e "\033[1m=== FTL demo: fusion=$FUSION | held-out fault, start time hidden ===\033[0m"
echo
printf '\033[1;32mftl@demo\033[0m:\033[1;34m~/ftl_ws\033[0m\$ '
for ((i=0; i<\${#CMD}; i++)); do printf '%s' "\${CMD:\$i:1}"; sleep 0.015; done
echo
\$CMD > "$LOG" 2>&1 &
LPID=\$!
echo -e "\033[2m(launch output -> $LOG)\033[0m"
sleep 8
python3 scripts/health_plot.py live --title "$FUSION (held-out fault)" --save "$BASE.png" >/dev/null 2>&1 &
PPID_PLOT=\$!
python3 scripts/demo_monitor.py &
MPID=\$!
SECONDS=0
while kill -0 \$LPID 2>/dev/null && [ \$SECONDS -lt $MAX ]; do sleep 1; done
if kill -0 \$LPID 2>/dev/null; then
  echo -e "\n\033[33m[demo] stopped after $MAX s (route not finished)\033[0m"
else
  echo -e "\n\033[32m[demo] route finished, launch exited\033[0m"
fi
kill -INT \$MPID 2>/dev/null; wait \$MPID 2>/dev/null
kill -INT \$PPID_PLOT 2>/dev/null
kill -INT \$LPID 2>/dev/null; sleep 4; kill -TERM \$LPID 2>/dev/null
pkill -f "[g]z sim" 2>/dev/null
echo
echo -e "\033[1m=== answer key (revealed after the run) ===\033[0m"
python3 - <<'PY'
import yaml
s = yaml.safe_load(open("$SCEN"))["scenario"]
for f in s["faults"]:
    extra = {k: v for k, v in f.items() if k not in ("name", "sensor", "type", "start", "duration")}
    print(f"  {f['name']}: {f['sensor']} {f['type']} {extra} from t={f['start']} s for {f['duration']} s")
PY
sleep 8
EOF
chmod +x "$INNER"

# Open the terminal first (the placer inside it makes it full-screen on the
# primary monitor), then start capturing, so no other window is recorded.
gnome-terminal --wait --geometry=230x55+0+0 --title="FTL demo ($FUSION)" -- bash "$INNER" &
GT=$!
sleep 2
echo "[record] capturing $SIZE at $OFFS of $DISPLAY -> $OUT"
ffmpeg -loglevel error -y -f x11grab -framerate 15 -video_size "$SIZE" -i "$DISPLAY+$OFFS" \
  -c:v libx264 -preset ultrafast -crf 30 -pix_fmt yuv420p "$OUT" &
FF=$!
wait "$GT"
kill -INT "$FF" 2>/dev/null; wait "$FF" 2>/dev/null
pkill -f "[g]z sim" 2>/dev/null || true
echo "[record] done: $OUT"
