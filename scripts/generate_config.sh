#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SETUP="$ROOT/config"

rm -rf "$SETUP/platform" "$SETUP/sensors" "$SETUP/manipulators" \
       "$SETUP/robot.urdf.xacro" "$SETUP/robot.srdf" "$SETUP/robot.srdf.xacro"

ros2 run clearpath_generator_common generate_description -s "$SETUP"
cp "$SETUP/urdf/robot.urdf.xacro" "$SETUP/robot.urdf.xacro"
ros2 run clearpath_generator_common generate_semantic_description -s "$SETUP"
ros2 run clearpath_generator_gz generate_launch -s "$SETUP"
ros2 run clearpath_generator_gz generate_param -s "$SETUP"
cp "$SETUP/urdf/robot.urdf.xacro" "$SETUP/robot.urdf.xacro"
cp "$SETUP/overrides/platform-service.launch.py" "$SETUP/platform/launch/platform-service.launch.py"
cp "$SETUP/overrides/diagnostic_updater.yaml" "$SETUP/platform/config/diagnostic_updater.yaml"
cp "$SETUP/overrides/diagnostic_aggregator.yaml" "$SETUP/platform/config/diagnostic_aggregator.yaml"

rm -f "$SETUP/sensors/config/imu_0.yaml" \
      "$SETUP/sensors/config/gps_0.yaml" \
      "$SETUP/platform/config/imu_filter.yaml"

echo "Generated and patched $SETUP"
