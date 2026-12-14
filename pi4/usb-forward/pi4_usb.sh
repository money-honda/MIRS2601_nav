#!/bin/bash
# Pi 4 側: 指定した USB 機器(既定は LiDAR)を USB/IP で Pi 5 に貸し出す。
# Pi 5 では直接挿したのと同じ機器・同じ /dev/serial/by-id/... として現れる(pi5/usb-forward/pi5_usb.sh)。
# カメラは対象外(映像は pi4/camera-forward で送る。USB/IP ではコマ落ちする)。
#
# 実行(パスワードを聞かれる場合あり):  bash pi4_usb.sh install      解除: bash pi4_usb.sh uninstall

# 貸し出す機器 "ベンダー:製品:シリアル" を空白区切りで。調べ方: SETUP.README.md
DEVICES=${DEVICES:-"10c4:ea60:467ff0fae9766644a3df8de4a4e8cc7b"}  # RPLIDAR (CP2102)

case "${1:-}" in
run)
    # root で動く(systemd)。挿された機器を見つけたら貸し出し状態にする。抜き差ししても2秒で戻る。
    modprobe usbip-host || exit 1
    usbipd & daemon=$!
    while kill -0 "$daemon" 2>/dev/null; do
        for d in /sys/bus/usb/devices/*; do
            [ -f "$d/serial" ] || continue
            case " $DEVICES " in *" $(cat "$d/idVendor"):$(cat "$d/idProduct"):$(cat "$d/serial") "*) ;; *) continue ;; esac
            [ "$(basename "$(readlink -f "$d/driver")")" = usbip-host ] || usbip bind -b "${d##*/}"
        done
        sleep 2
    done
    exit 1  # usbipd が落ちたら systemd に再起動させる
    ;;
install)
    sudo apt install -y usbip || exit 1
    echo usbip-host | sudo tee /etc/modules-load.d/mirs-usb.conf >/dev/null
    sudo tee /etc/systemd/system/mirs-usb.service >/dev/null <<EOF
[Unit]
Description=MIRS2601 USB devices lent to the Pi 5 (USB/IP)
After=network.target

[Service]
Environment="DEVICES=$DEVICES"
ExecStart=/bin/bash "$(realpath "$0")" run
Restart=always
RestartSec=2
# 認証がないので、直結ケーブル(Pi 5)以外からは接続させない。Wi-Fi 側からは届かない。
IPAddressAllow=192.168.50.0/24
IPAddressDeny=any

[Install]
WantedBy=multi-user.target
EOF
    sudo systemctl daemon-reload
    sudo systemctl enable mirs-usb
    sudo systemctl restart mirs-usb
    sleep 3
    systemctl is-active mirs-usb
    ;;
uninstall)
    sudo systemctl disable --now mirs-usb
    for b in $(usbip list -l 2>/dev/null | sed -n 's/^ - busid \([^ ]*\).*/\1/p'); do sudo usbip unbind -b "$b" 2>/dev/null; done
    sudo rm -f /etc/systemd/system/mirs-usb.service /etc/modules-load.d/mirs-usb.conf
    ;;
*)
    echo "使い方: bash pi4_usb.sh install|uninstall"
    exit 1
    ;;
esac
