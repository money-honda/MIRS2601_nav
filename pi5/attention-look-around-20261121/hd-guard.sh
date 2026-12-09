#!/usr/bin/env bash
# HD bench run: replace the body guard with the no-stop copy (hd_guard/front_obstacle_stop.py) until Ctrl+C,
# then start the original guard again. Wheels lifted only.
set -eo pipefail
root=/home/mirs2601/mirs260x_migration
copy=$(dirname "$(readlink -f "$0")")/hd_guard/front_obstacle_stop.py
cd "$root"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/tools/lidar-tailscale/fastdds.xml"

original="python3 $root/tools/front_obstacle_stop.py"
if pgrep -fx "$original" >/dev/null; then
    pkill -INT -fx "$original"
    for _ in $(seq 50); do pgrep -fx "$original" >/dev/null || break; sleep .1; done
    pgrep -fx "$original" >/dev/null && { echo '元のガードが終了しません。' >&2; exit 1; }
    echo '元のガードを止めました。'
fi
trap 'echo "元のガードを起動し直します。"; bash tools/mirs-command.sh guard' EXIT
echo 'ガードを外したコピーで動かします(Ctrl+Cで元に戻します)。'
python3 "$copy"
