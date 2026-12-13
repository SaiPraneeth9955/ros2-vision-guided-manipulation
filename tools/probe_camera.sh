#!/usr/bin/env bash
# Exercise real Gazebo RGB-D, ros_gz_bridge and TF without MoveIt or controllers.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
output=${1:?usage: bash tools/probe_camera.sh OUTPUT [CUBE_X CUBE_Y]}
cube_x=${2:-0.46}
cube_y=${3:--0.16}
declare -a processes=()
world=$(mktemp --suffix=.sdf)
cleanup() {
  if (("${#processes[@]}")); then
    for process in "${processes[@]}"; do
      kill -TERM -- "-$process" 2>/dev/null || true
    done
    wait "${processes[@]}" 2>/dev/null || true
  fi
  rm -f -- "$world"
}
trap cleanup EXIT
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-58}
export GZ_PARTITION="vision_camera_$$"
export PYTHONPATH="$root/src/vision_arm/scripts:${PYTHONPATH:-}"
export ROS_LOG_DIR
ROS_LOG_DIR=$(mktemp -d)
python3 - "$root/src/vision_arm/worlds/workcell.sdf" "$world" "$cube_x" "$cube_y" <<'PY'
import sys
import xml.etree.ElementTree as ET

path, output, x, y = sys.argv[1:]
model = ET.parse(path)
model.find("./world/model[@name='target_cube']/pose").text = f"{float(x)} {float(y)} .296 0 0 0"
model.write(output, encoding="utf-8", xml_declaration=True)
PY

setsid gz sim -r -s --headless-rendering -v 3 "$world" >"${output}_gazebo.log" 2>&1 &
processes+=("$!")
setsid ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p "config_file:=$root/src/vision_arm/config/bridge.yaml" \
  -p override_frame_id:=camera_optical_frame >"${output}_bridge.log" 2>&1 &
processes+=("$!")
setsid ros2 run tf2_ros static_transform_publisher --x .48 --z 1.18 --pitch 1.5707963267948966 \
  --frame-id base_link --child-frame-id camera_link >"${output}_mount.log" 2>&1 &
processes+=("$!")
setsid ros2 run tf2_ros static_transform_publisher --roll -1.5707963267948966 --yaw -1.5707963267948966 \
  --frame-id camera_link --child-frame-id camera_optical_frame >"${output}_optical.log" 2>&1 &
processes+=("$!")
setsid python3 "$root/src/vision_arm/scripts/localize" --ros-args -p use_sim_time:=true \
  >"${output}_localize.log" 2>&1 &
processes+=("$!")
python3 "$root/src/vision_arm/scripts/record_trial" "$output" --probe --warmup 10
