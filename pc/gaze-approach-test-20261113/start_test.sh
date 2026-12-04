#!/usr/bin/env bash
set -e
cd /home/mirs2601/mirs260x_migration
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/lidar-tailscale/fastdds.xml"
exec python3 updates/gaze-approach-test-20261113/run_test.py "$@"
