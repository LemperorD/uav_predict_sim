#!/usr/bin/env bash
set -eo pipefail
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE"
source /opt/ros/humble/setup.bash
if [[ -f install/setup.bash ]]; then
    source install/setup.bash
fi
colcon build --symlink-install "$@" --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
