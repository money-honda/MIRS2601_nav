#!/bin/bash
# Pi 5 側: Pi 4 が USB/IP で貸し出す USB 機器(LiDAR など)を、直接挿したのと同じようにつなぐ。
# 機器は普段どおり /dev/serial/by-id/... に現れるので、使う側の設定は変えなくてよい。
#
# Pi 5 のユーザーのまま(sudo なし)で実行。パスワードを聞かれる:
#   bash pi5_usb.sh install      解除: bash pi5_usb.sh uninstall

PI4_IP=${PI4_IP:-192.168.50.4}

case "${1:-}" in
run)
    # root で動く(systemd)。Pi 4 が貸し出している機器を全部つなぐ。使用中の機器は一覧に出ないので、二重につながない。
    # usbip list -r は機器名辞書の読み込みで 1 回 0.5 秒ほど CPU を使う。そこで、つながっている数が
    # これまでの最大より少ない間(起動直後・抜き差し・ケーブル断)は 3 秒ごと、全部つながっている間は 30 秒ごとに問い合わせる。
    # 接続数はカーネルの状態ファイル(sta 006 = 使用中)から読むので、こちらはほぼ負荷がない。
    modprobe vhci-hcd || exit 1
    max=1 n=0
    while true; do
        used=$(grep -c ' 006 ' /sys/devices/platform/vhci_hcd.0/status)
        [ "$used" -gt "$max" ] && max=$used
        if [ "$used" -lt "$max" ] || [ $((n++ % 10)) = 0 ]; then
            for b in $(usbip list -r "$PI4_IP" 2>/dev/null | sed -n 's/^ *\([0-9][0-9.-]*\): .*/\1/p'); do
                usbip attach -r "$PI4_IP" -b "$b" && echo "attached $b"
            done
        fi
        sleep 3
    done
    ;;
install)
    sudo apt install -y linux-tools-raspi || exit 1
    echo vhci-hcd | sudo tee /etc/modules-load.d/mirs-usb.conf >/dev/null
    sudo tee /etc/systemd/system/mirs-usb.service >/dev/null <<EOF
[Unit]
Description=MIRS2601 USB devices from the Pi 4 (USB/IP)
After=network.target

[Service]
Environment=PI4_IP=$PI4_IP
ExecStart=/bin/bash "$(realpath "$0")" run
Restart=always

[Install]
WantedBy=multi-user.target
EOF
    # SSH でログインした全員に、Pi 4 から来ている USB 機器を表示する
    sudo tee /etc/update-motd.d/61-mirs-usb >/dev/null <<'EOF'
#!/bin/sh
echo
echo "[MIRS] LiDAR などの USB 機器は Pi 4 に挿してあり、LAN 経由で Pi 5 に直接挿したのと同じように見えます。"
echo "       Pi 4 からつながっている機器(受信サービス: $(systemctl is-active mirs-usb)):"
usbip port 2>/dev/null | sed -n 's/^ *\(.*([0-9a-f]\{4\}:[0-9a-f]\{4\})\)$/         \1/p' | head -5
echo "       説明: ~/mirs/MIRS2601_nav/SETUP.README.md の「USB 機器を Pi 4 に挿し…」"
EOF
    sudo chmod +x /etc/update-motd.d/61-mirs-usb
    sudo systemctl daemon-reload
    sudo systemctl enable mirs-usb
    sudo systemctl restart mirs-usb
    sleep 5
    systemctl is-active mirs-usb
    ls -l /dev/serial/by-id
    ;;
uninstall)
    sudo systemctl disable --now mirs-usb
    for p in $(usbip port 2>/dev/null | sed -n 's/^Port \([0-9]*\):.*/\1/p'); do sudo usbip detach -p "$p"; done
    sudo rm -f /etc/systemd/system/mirs-usb.service /etc/modules-load.d/mirs-usb.conf /etc/update-motd.d/61-mirs-usb
    ;;
*)
    echo "使い方: bash pi5_usb.sh install|uninstall"
    exit 1
    ;;
esac
