#!/usr/bin/env bash
# Keep generated files and C++ compilation on the WSL Linux filesystem.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
workspace=${VISION_ARM_BUILD_ROOT:-"$HOME/.cache/vision-arm"}
packages=()
if [[ ${1:-} == --core-only ]]; then
  packages=(--packages-select arm_core)
fi
mkdir -p "$workspace"
colcon --log-base "$workspace/log" build --base-paths "$root/src" \
  --build-base "$workspace/build" --install-base "$workspace/install" "${packages[@]}" \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source "$workspace/install/local_setup.bash"
colcon --log-base "$workspace/test-log" test --base-paths "$root/src" \
  --build-base "$workspace/build" --install-base "$workspace/install" "${packages[@]}" \
  --event-handlers console_direct+
colcon test-result --test-result-base "$workspace/build" --verbose

if [[ ${VISION_ARM_RECORD_NUMERICAL:-0} == 1 ]]; then
  mkdir -p "$root/results/numerical"
  cp "$workspace/build/arm_core/benchmark.csv"{,.optimization.csv,.waypoints.csv} \
    "$root/results/numerical/"
fi
