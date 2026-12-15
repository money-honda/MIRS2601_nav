#!/usr/bin/env bash
# Force-quit a running MIRS trial (run.py / make approach) and its children, then send one zero velocity. Usage: make kill
# ponytail: SIGKILL at once, no clean-up. The drive stack (make up), the guard and the Jetson server are left running.
# After this, gsettings desktop changes are not restored: start run.py again and Ctrl+C once.
for pattern in 'search-only-trial\.sh' 'attention-look-around-20261121/run\.py' 'server\.py --mode bench' 'stress_relay\.py' 'user-data-dir=.*mirs-kiosk'; do
  pkill -9 -f -- "$pattern"
done
root=/home/mirs2601/mirs260x_migration
source /opt/ros/jazzy/setup.bash && source "$root/install/setup.bash" || exit 1
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$root/tools/lidar-tailscale/fastdds.xml"
timeout 10 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null && echo '強制終了しました。停止指令(速度0)を送りました。' \
  || echo '強制終了しましたが、停止指令を送れませんでした。ロボットの動力を切って確認してください。' >&2
