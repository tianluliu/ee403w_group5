#!/usr/bin/env bash
# Run the supervised calibration utility from an installed Pi workspace.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD"
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
exec python3 scripts/calibrate_physical.py "$@"
