#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
if [[ ! -d /opt/ros/jazzy/share/moveit_ros_move_group && -f ~/.cache/vision-arm-dependencies/env.sh ]]; then
  source ~/.cache/vision-arm-dependencies/env.sh
fi
workspace=${VISION_ARM_BUILD_ROOT:-"$HOME/.cache/vision-arm"}
source "$workspace/install/local_setup.bash"
exec "$@"
