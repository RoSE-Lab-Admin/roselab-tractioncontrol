#!/usr/bin/env bash
# record_run.sh: record one traction run with ros2 bag, with traction_node in monitor mode.
#
#   ros2 run rosey_traction record_run.sh <run_name> [mocap_topic]
#
# Before recording it checks that traction_node is running and that `enabled` is false
# (monitor mode), saves the node's parameters (params.yaml, for an exact offline replay) and
# asks for a few notes (notes.txt). Stop the recording with Ctrl-C.
#
# Output: $TRACTION_BAG_DIR (default ~/traction_bags)/<date>_<time>_<run_name>/
#   bag/         the recording (mcap)
#   params.yaml  ros2 param dump /traction_node at the start of the run
#   notes.txt    date, terrain, load, description, topics
#
# Replay it afterwards with:
#   ros2 run rosey_traction replay_bag <run>/bag --params <run>/params.yaml [--mocap-topic T]

set -euo pipefail

usage() {
  echo "usage: $(basename "$0") <run_name> [mocap_topic]" >&2
  echo "  run_name: letters, digits, '-' and '_' only, e.g. sandbox_flat_01" >&2
  exit 2
}

die() {
  echo "record_run: $*" >&2
  exit 1
}

[[ $# -ge 1 && $# -le 2 ]] || usage
RUN_NAME="$1"
MOCAP_TOPIC="${2:-}"
[[ "$RUN_NAME" =~ ^[A-Za-z0-9_-]+$ ]] || usage

command -v ros2 > /dev/null || die "ros2 not found; source the workspace first"

# 1. traction_node is up and in monitor mode.
if ! ros2 node list 2> /dev/null | grep -qx "/traction_node"; then
  die "traction_node is not running. Launch with traction:=true, e.g.
  ros2 launch rosey_bringup hardware_startup.launch.py traction:=true"
fi
ENABLED="$(ros2 param get /traction_node enabled 2>&1 || true)"
case "$ENABLED" in
  *"Boolean value is: False"*) ;;
  *"Boolean value is: True"*)
    die "traction_node has enabled=true. Recording runs are monitor-mode only:
  ros2 param set /traction_node enabled false" ;;
  *) die "could not read /traction_node enabled: $ENABLED" ;;
esac
IMU_TOPIC="$(ros2 param get /traction_node imu_topic 2> /dev/null | sed -n 's/^String value is: //p')"
IMU_TOPIC="${IMU_TOPIC:-/imu/data}"

# 2. Topics.
TOPICS=(
  /dynamic_joint_states
  /joint_states
  "$IMU_TOPIC"
  /cmd_vel
  /traction/cmd_vel
  /traction/state
  /tf
  /tf_static
  /odometry/filtered
  /roseybot_base_controller/odom
)
[[ -n "$MOCAP_TOPIC" ]] && TOPICS+=("$MOCAP_TOPIC")

AVAILABLE="$(ros2 topic list 2> /dev/null || true)"
MISSING=()
for t in "${TOPICS[@]}"; do
  grep -qx -- "$t" <<< "$AVAILABLE" || MISSING+=("$t")
done
if [[ ${#MISSING[@]} -gt 0 ]]; then
  echo "warning: not published right now (recorded if they appear): ${MISSING[*]}" >&2
fi
if [[ -z "$MOCAP_TOPIC" ]]; then
  echo "warning: no mocap topic given; slip cannot be checked against ground truth" >&2
fi

# 3. Run folder, parameters and notes.
OUT_ROOT="${TRACTION_BAG_DIR:-$HOME/traction_bags}"
STAMP="$(date +%Y-%m-%d_%H%M%S)"
RUN_DIR="$OUT_ROOT/${STAMP}_${RUN_NAME}"
[[ -e "$RUN_DIR" ]] && die "$RUN_DIR already exists"
mkdir -p "$RUN_DIR"

ros2 param dump /traction_node > "$RUN_DIR/params.yaml" ||
  die "ros2 param dump /traction_node failed"

read -r -p "Terrain (e.g. sandbox flat, 10 deg slope, lab floor): " TERRAIN
read -r -p "Load (payload on the rover, kg, or 'none'): " LOAD
read -r -p "Run description (what you will drive): " DESCRIPTION

{
  echo "run: $RUN_NAME"
  echo "date: $(date '+%Y-%m-%d %H:%M:%S %Z')"
  echo "host: $(hostname)"
  echo "terrain: $TERRAIN"
  echo "load: $LOAD"
  echo "description: $DESCRIPTION"
  echo "mocap topic: ${MOCAP_TOPIC:-none}"
  echo "imu topic: $IMU_TOPIC"
  echo "topics: ${TOPICS[*]}"
  if [[ ${#MISSING[@]} -gt 0 ]]; then echo "not published at start: ${MISSING[*]}"; fi
  echo "traction_node enabled: false (checked)"
} > "$RUN_DIR/notes.txt"

# 4. Record until Ctrl-C. The INT handler keeps this script alive to finish up after ros2 bag
# stops (a handler, not an ignore, so ros2 bag still gets the Ctrl-C).
echo
echo "Recording to $RUN_DIR/bag. Press Ctrl-C to stop."
trap 'true' INT
set +e
ros2 bag record -s mcap -o "$RUN_DIR/bag" "${TOPICS[@]}"
set -e
trap - INT

echo
if [[ -d "$RUN_DIR/bag" ]]; then
  ros2 bag info "$RUN_DIR/bag" | tee "$RUN_DIR/bag_info.txt"
  echo "stopped: $(date '+%Y-%m-%d %H:%M:%S %Z')" >> "$RUN_DIR/notes.txt"
  echo
  echo "Saved $RUN_DIR"
  echo "Replay: ros2 run rosey_traction replay_bag $RUN_DIR/bag --params $RUN_DIR/params.yaml" \
    "${MOCAP_TOPIC:+--mocap-topic $MOCAP_TOPIC}"
else
  die "no bag was written in $RUN_DIR"
fi
