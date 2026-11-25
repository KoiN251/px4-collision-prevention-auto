#!/usr/bin/env bash
# usage: run_calibration.sh ACC:SPEED ...   (one fresh SITL per run, CP disabled)
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"; HERE="${ROOT}/Tools/simulation/cp_stop/calibration"
LOG_DIR="${ROOT}/build/px4_sitl_default/rootfs/log"; WORK="${TMPDIR:-/tmp}/cp_calib"; mkdir -p "$WORK"
stop_sim(){ pkill -INT -x px4 2>/dev/null; sleep 4; pkill -f "[g]z sim" 2>/dev/null; sleep 2; pkill -9 -f "[g]z sim" 2>/dev/null; pkill -9 -x px4 2>/dev/null; true; }
for spec in "$@"; do
  IFS=: read -r ACC SPEED JERK <<<"$spec"; JERK=${JERK:-4}; NAME="acc${ACC}_v${SPEED}_j${JERK}"; echo "=== $NAME"
  stop_sim; before=$(ls -t "$LOG_DIR"/*/*.ulg 2>/dev/null | head -1)
  (cd "$ROOT" && tail -f /dev/null | HEADLESS=1 make px4_sitl gz_x500_lidar_2d_360_cp_obstacle_course) >"$WORK/${NAME}_px4.log" 2>&1 &
  for _ in $(seq 1 90); do sleep 2; grep -q "Startup script returned" "$WORK/${NAME}_px4.log" && break; done; sleep 8
  python3 "$HERE/fly_brake_test.py" --acc "$ACC" --speed "$SPEED" --jerk "$JERK" | tee "$WORK/${NAME}_fly.log"
  sleep 2; stop_sim
  log=$(ls -t "$LOG_DIR"/*/*.ulg | head -1)
  if [ "$log" == "$before" ]; then echo "RESULT $NAME no new log"; continue; fi
  echo "RESULT $NAME $(python3 "$HERE/analyze_brake.py" "$log")"
done
