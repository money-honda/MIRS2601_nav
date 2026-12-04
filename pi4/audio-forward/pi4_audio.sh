#!/bin/bash
# Pi 4 側: Pi 5 の音声を LAN ケーブル経由で受け取り、Pi 4 のスピーカーから鳴らす。
#
# 音を出すユーザー(sudo なし)で実行:  bash pi4_audio.sh install
# Pi 4 の IP が違う場合:              PI4_IP=x.x.x.x bash pi4_audio.sh install
# 解除:  systemctl --user disable --now mirs-audio  (その後再起動)

PI4_IP=${PI4_IP:-192.168.50.4}
PORT=4713

# LAN 側の IP だけで音声を受け付ける。
# ponytail: 認証なし。直結ケーブル専用。共有 LAN に繋ぐなら cookie 認証にする。
ensure() {
    pactl list short modules | grep -qF "listen=$PI4_IP" ||
        pactl load-module module-native-protocol-tcp \
            "port=$PORT" "listen=$PI4_IP" auth-anonymous=true
}

case "${1:-}" in
run)
    # 起動順やケーブル抜き差しに関係なく復帰するよう、5秒ごとに確認する。
    while true; do ensure; sleep 5; done
    ;;
install)
    command -v pactl >/dev/null || { echo "先に: sudo apt install pipewire-pulse pulseaudio-utils alsa-utils"; exit 1; }
    mkdir -p ~/.config/systemd/user
    cat >~/.config/systemd/user/mirs-audio.service <<EOF
[Unit]
Description=MIRS2601 audio receiver (Pi 4)
After=pipewire-pulse.service pulseaudio.service

[Service]
Environment=PI4_IP=$PI4_IP
ExecStart=/bin/bash "$(realpath "$0")" run
Restart=always

[Install]
WantedBy=default.target
EOF
    systemctl --user daemon-reload
    systemctl --user enable mirs-audio
    systemctl --user restart mirs-audio
    # ログインしていなくても起動時に動かす
    loginctl enable-linger "$USER" || echo "必要なら: sudo loginctl enable-linger $USER"
    ;;
*)
    echo "使い方: bash pi4_audio.sh install"
    exit 1
    ;;
esac
