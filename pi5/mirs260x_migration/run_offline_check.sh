#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u
export ROS_DOMAIN_ID=91
env --default-signal=INT ros2 launch mirs offline_check.launch.py > offline-native.log 2>&1 &
launch_pid=$!
cleanup() {
  kill -INT "$launch_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT
ready=false
for i in $(seq 1 60); do
  if ! kill -0 "$launch_pid" 2>/dev/null; then
    tail -n 30 offline-native.log
    exit 1
  fi
  if grep -q 'Managed nodes are active' offline-native.log; then
    # map and navigation have separate lifecycle managers.
    if [ "$(grep -c 'Managed nodes are active' offline-native.log)" -ge 2 ]; then
      ready=true
      break
    fi
  fi
  sleep 1
done
if [ "$ready" != true ]; then
  tail -n 30 offline-native.log
  exit 1
fi
timeout 90 python3 src/mirs/scripts/offline_verify.py | tee offline-verification.json
