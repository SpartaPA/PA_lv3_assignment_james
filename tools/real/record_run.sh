#!/bin/bash
set -euo pipefail
OUT_ROOT="$HOME/lv3_runs/run_bags"
OUT="$OUT_ROOT/$(date +%H%M%S)_$1"
POINTER="$OUT_ROOT/.current_recording"
mkdir -p "$OUT_ROOT"
READY="$OUT/recording_ready"
LOG="$OUT_ROOT/$(basename "$OUT").rosbag.log"
BAG_PID=""
cleanup() {
  [ -n "$BAG_PID" ] && kill -TERM "$BAG_PID" 2>/dev/null || true
  [ -f "$POINTER" ] && [ "$(cat "$POINTER" 2>/dev/null)" = "$OUT" ] && rm -f "$POINTER"
}
trap cleanup EXIT INT TERM
RECORD_WAIT_S="${RECORD_WAIT_S:-40}"
required=(/mission/status /safety/status /control/status /perception/status /odom /scan /joint_states)
deadline=$((SECONDS + RECORD_WAIT_S))
while [ "$SECONDS" -lt "$deadline" ]; do
  topics="$(timeout 5 ros2 topic list 2>/dev/null || true)"
  missing=""
  for topic in "${required[@]}"; do
    grep -qx "$topic" <<<"$topics" || missing="$missing $topic"
  done
  [ -z "$missing" ] && break
  sleep 1
done
if [ -n "$missing" ]; then
  echo "bag record prerequisites missing:$missing" >&2
  exit 1
fi
topics=(/tf /tf_static /tf_mission /robot_description /joint_states /odom /scan /imu /map /amcl_pose /plan /local_plan /cmd_vel /safety/cmd_vel_out /safety/events /safety/status /safety/estop /safety/heartbeat /recycle/objects /recycle/bin_objects /perception/object_map /perception/object_map/markers /mission/instruction /mission/status /mission/run_log /control/status /control/run_log /perception/status /manipulation/holding /rosout)
printf '%s\n' "$OUT" > "$POINTER.tmp"
mv "$POINTER.tmp" "$POINTER"
ros2 bag record -s mcap -o "$OUT" --topics "${topics[@]}" > "$LOG" 2>&1 &
BAG_PID=$!
for _ in $(seq 1 30); do
  if [ -d "$OUT" ] && grep -q "Recording" "$LOG" 2>/dev/null && kill -0 "$BAG_PID" 2>/dev/null; then
    touch "$READY"
    break
  fi
  kill -0 "$BAG_PID" 2>/dev/null || break
  sleep 1
done
if [ ! -f "$READY" ]; then
  echo "ros2 bag record failed to become ready" >&2
  tail -40 "$LOG" >&2 || true
  exit 1
fi
wait "$BAG_PID"
