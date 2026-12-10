#!/bin/bash
# Pi 5 側: Pi 4 から届くカメラ映像を、Pi 5 の普通の USB カメラと同じように見せる。
#   /dev/v4l/by-id/mirs-pi4-camera-video-index0 に現れ、どのプログラムからも
#   cv2.VideoCapture などでそのまま開ける。複数のプログラムが同時に読める。
#
# Pi 5 のユーザーのまま(sudo なし)で実行。管理者権限が要る箇所はパスワードを聞かれる:
#   bash pi5_camera.sh install      解除: bash pi5_camera.sh uninstall

PI4_URL=${PI4_URL:-tcp://192.168.50.4:8554}
LINK=/dev/v4l/by-id/mirs-pi4-camera-video-index0

case "${1:-}" in
run)
    # Pi 4 が送ってくる間 MJPEG を展開して仮想カメラへ書く。切れたら2秒後につなぎ直す。
    ERR=/dev/shm/mirs-pi4-camera.err
    while true; do
        ffmpeg -hide_banner -nostdin -loglevel warning -fflags nobuffer -f mjpeg -i "$PI4_URL" \
            -vf scale=in_range=pc:out_range=tv -pix_fmt yuyv422 -f v4l2 "$LINK" 2>&1 | tee "$ERR" >&2  # カメラは全範囲、読む側は制限範囲として扱う
        # 配信が途中で切れると仮想カメラが固まり、以後書き込めなくなる(v4l2loopback 0.12)。
        # 終了すると systemd が ExecStartPre でドライバーを入れ直してから起動し直す。
        grep -q VIDIOC_G_FMT "$ERR" && exit 1
        sleep 2
    done
    ;;
install)
    sudo apt install -y v4l2loopback-dkms ffmpeg || exit 1
    # exclusive_caps=1: 映像が来ていない間は開けない(USB カメラが抜けているのと同じ)
    # 番号は固定しない(Pi 5 は video19 以降を画像処理装置が使う)。名前でリンクを作る。
    echo 'options v4l2loopback card_label="MIRS Pi4 camera (LAN)" exclusive_caps=1 max_buffers=2' |
        sudo tee /etc/modprobe.d/mirs-pi4-camera.conf >/dev/null
    echo v4l2loopback | sudo tee /etc/modules-load.d/mirs-pi4-camera.conf >/dev/null
    echo 'SUBSYSTEM=="video4linux", ATTR{name}=="MIRS Pi4 camera (LAN)", SYMLINK+="v4l/by-id/mirs-pi4-camera-video-index0"' |
        sudo tee /etc/udev/rules.d/60-mirs-pi4-camera.rules >/dev/null
    sudo tee /etc/systemd/system/mirs-pi4-camera.service >/dev/null <<EOF
[Unit]
Description=MIRS2601 camera from the Pi 4 -> $LINK
After=network.target
StartLimitIntervalSec=0

[Service]
User=$USER
SupplementaryGroups=video
# 起動のたびにドライバーを入れ直し、固まった仮想カメラを戻す(誰かが開いたままなら失敗するが、そのまま起動する)
ExecStartPre=-+/bin/sh -c 'modprobe -r v4l2loopback; modprobe v4l2loopback && udevadm trigger --subsystem-match=video4linux && udevadm settle'
ExecStart=/bin/bash "$(realpath "$0")" run
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
    # SSH でログインした全員に、カメラの場所と状態を表示する
    sudo tee /etc/update-motd.d/60-mirs-pi4-camera >/dev/null <<'EOF'
#!/bin/sh
state=$(systemctl is-active mirs-pi4-camera)
echo
echo "[MIRS] カメラは Pi 4 につながっています(Pi 5 の電流不足のため)。"
echo "       Pi 5 では USB カメラと同じように使えます: /dev/v4l/by-id/mirs-pi4-camera-video-index0"
echo "       受信サービス: $state   説明: ~/mirs/MIRS2601_nav/SETUP.README.md の「カメラを Pi 4 につなぎ…」"
EOF
    sudo chmod +x /etc/update-motd.d/60-mirs-pi4-camera
    sudo systemctl stop mirs-pi4-camera 2>/dev/null  # 再実行時: 使用中だとドライバーを入れ直せない
    sudo modprobe -r v4l2loopback 2>/dev/null
    sudo modprobe v4l2loopback && sudo udevadm trigger --subsystem-match=video4linux && sudo udevadm settle
    sudo systemctl daemon-reload
    sudo systemctl enable --now mirs-pi4-camera
    sleep 4
    ls -l "$LINK" && systemctl is-active mirs-pi4-camera
    ;;
uninstall)
    sudo systemctl disable --now mirs-pi4-camera
    sudo rm -f /etc/systemd/system/mirs-pi4-camera.service /etc/update-motd.d/60-mirs-pi4-camera \
        /etc/udev/rules.d/60-mirs-pi4-camera.rules /etc/modules-load.d/mirs-pi4-camera.conf \
        /etc/modprobe.d/mirs-pi4-camera.conf
    sudo modprobe -r v4l2loopback
    ;;
*)
    echo "使い方: bash pi5_camera.sh install|uninstall"
    exit 1
    ;;
esac
