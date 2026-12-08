#!/bin/bash
# Pi 4 側: USB カメラの映像(MJPEG)を再圧縮せずに、LAN ケーブル経由で Pi 5 へ渡す。
# Pi 5 は自分に USB カメラがないとき tcp://192.168.50.4:8554 を読む(pi5/attention-look-around-20261121/pi4_camera.py)。
#
# カメラを使うユーザー(sudo なし)で実行:  bash pi4_camera.sh install
# 解除:  systemctl --user disable --now mirs-camera

PI4_IP=${PI4_IP:-192.168.50.4}
PORT=${PORT:-8554}
SIZE=${SIZE:-1920x1080}  # Pi 5 の測定用カメラ・接近試験と同じ
FPS=${FPS:-15}

case "${1:-}" in
run)
    # カメラと LAN の IP がそろったら送る。Pi 5 が切断するたび、抜き差しのたびに開き直す。
    # ponytail: 認証なし・1台だけ受け付ける。直結ケーブル専用。
    while true; do
        camera=$(ls /dev/v4l/by-id/*-video-index0 2>/dev/null | head -1)
        if [ -n "$camera" ] && ip -4 -o addr show | grep -qF " $PI4_IP/"; then
            # listen_timeout: 誰も来ないまま抜かれたカメラを掴み続けないよう、30秒で開き直す
            ffmpeg -hide_banner -nostdin -loglevel warning \
                -f v4l2 -input_format mjpeg -video_size "$SIZE" -framerate "$FPS" -i "$camera" \
                -c copy -f mjpeg "tcp://$PI4_IP:$PORT?listen=1&listen_timeout=30000"
        fi
        sleep 2
    done
    ;;
install)
    command -v ffmpeg >/dev/null || { echo "先に: sudo apt install -y ffmpeg"; exit 1; }
    mkdir -p ~/.config/systemd/user
    cat >~/.config/systemd/user/mirs-camera.service <<EOF
[Unit]
Description=MIRS2601 camera forwarder (Pi 4 -> Pi 5)

[Service]
Environment=PI4_IP=$PI4_IP
ExecStart=/bin/bash "$(realpath "$0")" run
Restart=always

[Install]
WantedBy=default.target
EOF
    systemctl --user daemon-reload
    systemctl --user enable mirs-camera
    systemctl --user restart mirs-camera
    # ログインしていなくても起動時に動かす
    loginctl enable-linger "$USER" || echo "必要なら: sudo loginctl enable-linger $USER"
    ;;
*)
    echo "使い方: bash pi4_camera.sh install"
    exit 1
    ;;
esac
