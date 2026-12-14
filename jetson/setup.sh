#!/usr/bin/env bash
# Jetson の初回準備(ネットワークにつないだ状態で、sudo 不要の部分だけ)。リポジトリを ~/MIRS2601_nav に置いて実行する。
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
venv=${CAMERA_VENV:-$HOME/mirs-camera-venv}

# カメラ用 Python 環境(ストレス評価サーバーの venv とは別。onnxruntime の CPU/GPU 版が衝突するため)
[ -d "$venv" ] || python3 -m venv "$venv"
"$venv/bin/pip" install --upgrade pip
"$venv/bin/pip" install numpy opencv-python-headless mediapipe onnxruntime
code=$repo/pi5/mirs260x_migration/tools/camera_identity_approach
(cd "$code" && "$venv/bin/python" fetch_models.py && "$venv/bin/python" fetch_identity_models.py)

mkdir -p "$HOME/mirs-data/logs" "$HOME/mirs-data/maps"
docker build --network host -t mirs-sensing "$repo/jetson"
echo "次: sudo cp jetson/camera/mirs-camera.service /etc/systemd/system/ && sudo systemctl enable --now mirs-camera"
echo "    docker compose -f jetson/compose.yaml up -d"
