# Shared helpers for the ftl scripts (sourced, not executed).
FTL_DEFAULT_WS="$HOME/ftl_ws"
FTL_EXCLUDES=(--exclude build/ --exclude install/ --exclude log/ --exclude bags/
              --exclude _to_delete/ --exclude '__pycache__/' --exclude '.pytest_cache/'
              --exclude '*.pyc' --exclude smoke_test_report.json --exclude route_check.png)

info()  { printf '\033[1;34m[ftl]\033[0m %s\n' "$*"; }
warn()  { printf '\033[1;33m[ftl] WARNING:\033[0m %s\n' "$*"; }
die()   { printf '\033[1;31m[ftl] ERROR:\033[0m %s\n' "$*" >&2; exit 1; }

# Convert CRLF -> LF for text files (files edited on Windows).
normalize_eol() {
  local dir="$1"
  find "$dir" -type f \( -name '*.sh' -o -name '*.py' -o -name '*.yaml' -o -name '*.xml' \
       -o -name '*.cfg' -o -name '*.md' -o -name '*.sdf' -o -name '*.txt' \) \
       -not -path '*/build/*' -not -path '*/install/*' -not -path '*/log/*' \
       -exec sed -i 's/\r$//' {} +
}

source_ros() {
  [ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy not found in /opt/ros/jazzy (run setup_ubuntu.sh --install-ros)"
  # setup.bash is not 'set -u' safe
  set +u; source /opt/ros/jazzy/setup.bash; set -u
}

source_ws() {
  local ws="$1"
  [ -f "$ws/install/setup.bash" ] || die "workspace not built: $ws/install/setup.bash missing"
  set +u; source "$ws/install/setup.bash"; set -u
}
