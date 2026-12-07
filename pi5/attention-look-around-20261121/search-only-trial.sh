#!/usr/bin/env bash
set -eo pipefail
case "${1-}" in
    '') trial_args=(--search-only) ;;
    --approach) trial_args=() ;;
    *) exit 2 ;;
esac
shift $(( $# ? 1 : 0 ))  # remaining arguments (e.g. --stress-url ...) go to run.py

root=/home/mirs2601/mirs260x_migration
trial=${TRIAL:-$(dirname "$(readlink -f "$0")")/run.py}  # this copy's run.py, not an old deployed folder
settings="$root/tools/motion_settings.py"
cd "$root"
mkdir -p "$root/logs"
exec > >(tee -a "$root/logs/trial-$(date +%Y%m%d-%H%M%S).log") 2>&1  # keep every run's console output
test -f "$trial"

source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/tools/lidar-tailscale/fastdds.xml"

# The LiDAR can stall after a USB glitch while its process keeps running. Check before changing any setting.
lidar_ok() { timeout 10 ros2 topic echo --once --field header.stamp.sec /scan_raw >/dev/null 2>&1; }
if ! lidar_ok; then
    echo 'LiDARの出力が止まっています。復旧します。'
    bash tools/mirs-command.sh recover-view || true
    lidar_ok || { echo 'LiDARを復旧できません。配線・電源・USBを確認してください。' >&2; exit 1; }
fi
echo 'LiDARの出力を確認しました。'

# While the trial runs, keep checking. recover-view refuses to act while the robot is moving.
stop_watchdog() { [[ -n "${watchdog-}" ]] && kill "$watchdog" 2>/dev/null || true; }
trap stop_watchdog EXIT
(
    while sleep 15; do
        lidar_ok || { echo 'LiDARの出力が止まりました。復旧を試みます。'
                      bash tools/mirs-command.sh recover-view || echo 'いまは復旧できません(走行中など)。次の確認で再試行します。'; }
    done
) &
watchdog=$!

mkdir -p "$root/logs" "$root/backups"
exec 9>"$root/logs/search-only-trial.lock"
flock -n 9 || { echo '別の探索試験が実行中です。' >&2; exit 1; }

backup_dir=$(mktemp -d "$root/backups/search-only-trial.XXXXXXXX")
original="$backup_dir/motion_settings.py"
enabled="$backup_dir/obstacle-stop-on.py"
cp -p -- "$settings" "$original"

PYTHONPATH="$root/tools" python3 - "$original" "$enabled" <<'PY'
import json
import re
import subprocess
import sys
import time
from pathlib import Path
from urllib.error import URLError
from urllib.request import ProxyHandler, build_opener

from motion_settings import MOTION_SETTINGS_ID, OBSTACLE_STOP_ENABLED

opener = build_opener(ProxyHandler({}))


def read_status():
    try:
        with opener.open('http://127.0.0.1:8767/status', timeout=2) as response:
            status = json.load(response)
        if not isinstance(status, dict):
            raise ValueError('Unexpected navigation status')
        return status
    except URLError as exc:
        if isinstance(exc.reason, ConnectionRefusedError):
            return None
        raise SystemExit('走行状態を取得できません。make statusで起動状況を確認してください。')
    except (OSError, ValueError):
        raise SystemExit('走行状態の応答を確認できません。make statusで起動状況を確認してください。')


def require_idle(status):
    if status.get('active') is not False or status.get('requested_linear_mps') != 0:
        raise SystemExit('別の走行が動作中か、停止状態を確認できません。')


status = read_status()
if status is not None:
    require_idle(status)
if status is None or status.get('guard_fresh') is not True:
    print('走行状態の確認に必要な処理を起動します。', flush=True)
    try:
        subprocess.run(['bash', 'tools/mirs-command.sh', 'up'], check=True, timeout=120)
    except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired):
        raise SystemExit('起動の準備が完了しませんでした。上のエラーとmake statusを確認してください。')
    deadline = time.monotonic() + 8
    while True:
        status = read_status()
        if status is not None:
            require_idle(status)
            if status.get('guard_fresh') is True and status.get('motion_settings_match'):
                break
        if time.monotonic() >= deadline:
            raise SystemExit('起動後の走行状態を確認できません。make statusで確認してください。')
        time.sleep(.25)

if (not status.get('motion_settings_match')
        or status.get('motion_settings_id') != MOTION_SETTINGS_ID
        or status.get('obstacle_stop_enabled') is not OBSTACLE_STOP_ENABLED):
    raise SystemExit('停止状態と稼働中の設定を確認できません。')

original, enabled = map(Path, sys.argv[1:])
if not OBSTACLE_STOP_ENABLED:
    content, count = re.subn(
        rb'(?m)^(OBSTACLE_STOP_ENABLED\s*=\s*)False\b', rb'\g<1>True',
        original.read_bytes())
    if count != 1:
        raise SystemExit('障害物停止の設定行を特定できません。')
    enabled.write_bytes(content)
PY

if [[ -f "$enabled" ]]; then
    restore() {
        local result=$?
        stop_watchdog
        trap - EXIT
        if cmp -s -- "$settings" "$enabled"; then
            if cp -p -- "$original" "$settings.search-only-restore" &&
                    mv -fT -- "$settings.search-only-restore" "$settings" &&
                    bash tools/mirs-command.sh reload-motion; then
                echo '試験前の障害物停止設定に戻しました。'
            else
                echo "設定の復旧を確認できません。退避先 $original" >&2
                result=1
            fi
        elif ! cmp -s -- "$settings" "$original"; then
            echo "試験中に設定ファイルが変更されました。退避先 $original" >&2
            result=1
        fi
        exit "$result"
    }
    trap restore EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    cmp -s -- "$settings" "$original"
    cp -- "$enabled" "$settings.search-only-enable"
    mv -fT -- "$settings.search-only-enable" "$settings"
    bash tools/mirs-command.sh reload-motion
fi

python3 "$trial" --drive "${trial_args[@]}" "$@"
