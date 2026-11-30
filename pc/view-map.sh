#!/bin/bash
set -e
source /home/money/lidar-pc-view/map-env.sh
ssh -S "${MIRS_SSH_CONTROL:-/tmp/mirs2601-codex-20261013}" -o ControlMaster=auto -o ControlPersist=30m -o ConnectTimeout=8 mirs2601@100.110.57.46 true
python3 /home/money/lidar-pc-view/launch_map_pc.py

