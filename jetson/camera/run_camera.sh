#!/usr/bin/env bash
# Jetson の USB カメラ + 人物認識(顔向き・顔識別・評価対象の顔追従)を常時動かす。起動時に systemd から呼ぶ。
# 認識結果は 127.0.0.1:8786(本体)と、LAN 側 $LAN_IP:8786(/target-status と /face.jpg だけ)で Pi 5 に渡す。
set -eo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
code=$repo/pi5/mirs260x_migration/tools/camera_identity_approach
venv=${CAMERA_VENV:-$HOME/mirs-camera-venv}
LAN_IP=${LAN_IP:-192.168.50.6}; PORT=${PORT:-8786}

until [ "$(ls /dev/v4l/by-id/*-video-index0 2>/dev/null | wc -l)" = 1 ]; do
    echo 'USB カメラ(1台)を待っています'; sleep 1
done
device=$(ls /dev/v4l/by-id/*-video-index0)

python3 "$repo/jetson/camera/lan_gate.py" "$LAN_IP" "$PORT" & gate=$!
trap 'kill $gate 2>/dev/null' EXIT

# run.py の camera() と同じ環境。1920x1080 で取り、確定した顔だけを追う(ストレス評価用)。
MIRS_SFACE_BACKEND=onnxruntime MIRS_SELECTED_FACE_TRACKING=0 MIRS_STRESS_CAPTURE=1920x1080 \
MIRS_SFACE_PROVENANCE=$repo/pi5/mirs260x_migration/updates/camera-approach-resume-20261031/sface-runtime-provenance.json \
"$venv/bin/python" "$repo/pi5/attention-look-around-20261121/camera_entry.py" "$code" \
    --width 1280 --height 720 --device "$device" --port "$PORT"
