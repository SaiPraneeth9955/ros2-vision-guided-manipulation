#!/usr/bin/env bash
# Record a separate visualization trial so GUI load does not affect benchmark timings.
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
output=${1:?usage: bash tools/run_visual.sh OUTPUT}
mkdir "$output"
export GZ_PARTITION="vision_arm_gui_$$"
export ROS_DOMAIN_ID=78
export ROS_LOG_DIR="$output/gui_ros_logs"
setsid bash "$root/tools/run.sh" ros2 launch vision_arm workcell.launch.py rviz:=true headless:=false \
  >"$output/launch.log" 2>&1 &
server=$!
cleanup() {
  kill -INT -- "-$server" 2>/dev/null || true
  wait "$server" 2>/dev/null || true
}
trap cleanup EXIT
bash "$root/tools/run.sh" ros2 run vision_arm record_trial "$output/visual_trial" --warmup 10 &
recorder=$!

for ((counter = 0; counter < 65; ++counter)); do
  if [[ ! -f "$output/rviz.png" ]] && grep -q 'tracking,approach,' "$output/launch.log"; then
    python3 "$root/tools/capture_x11.py" 'RViz' "$output/rviz.png" >>"$output/capture.log" 2>&1 || true
  fi
  if [[ ! -f "$output/gazebo.png" ]] && grep -q 'grasp_aperture,lift,' "$output/launch.log"; then
    python3 "$root/tools/capture_x11.py" 'Gazebo Sim' "$output/gazebo.png" >>"$output/capture.log" 2>&1 || true
  fi
  if [[ -f "$output/rviz.png" && -f "$output/gazebo.png" ]] || ! kill -0 "$recorder" 2>/dev/null; then
    break
  fi
  sleep 1
done
wait "$recorder"
bash "$root/tools/run.sh" python3 "$root/tools/probe_interfaces.py" >"$output/interfaces.json"
python3 - "$output" <<'PY'
import json
from pathlib import Path
import sys

folder = Path(sys.argv[1])
trial = json.loads((folder / "visual_trial" / "summary.json").read_text())
if trial["status"] != "succeeded":
    raise SystemExit(trial["status"])
if any(not (folder / f"{app}.png").is_file() for app in ("gazebo", "rviz")):
    raise SystemExit("Missing application capture")
PY
