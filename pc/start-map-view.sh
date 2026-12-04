#!/bin/bash
source /home/money/lidar-pc-view/map-env.sh
set -o pipefail
ssh -S "${MIRS_SSH_CONTROL:-/tmp/mirs2601-codex-20261013}" -o ConnectTimeout=8 mirs2601@100.110.57.46 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=/home/mirs2601/mirs260x_migration/tools/lidar-tailscale/fastdds.xml; python3 /home/mirs2601/mirs260x_migration/tools/map_ssh_stream.py' | python3 /home/money/lidar-pc-view/map_ssh_republish.py

