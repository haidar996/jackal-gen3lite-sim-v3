#!/usr/bin/env bash
set -eo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
fi

if [ ! -f install/setup.bash ]; then
  echo "install/setup.bash not found; run: colcon build --symlink-install" >&2
  exit 1
fi

source install/setup.bash

exec .venv-hand/bin/python -m jackal_gen3lite_teleop.hand_teleop_patterns "$@"
