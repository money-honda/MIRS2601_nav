#!/bin/bash
# Pi 5 側: Pi 5 の音声を LAN ケーブル経由で Pi 4 へ送る。先に Pi 4 側を設定する。
#
# 音を出すユーザー(sudo なし)で実行:  bash pi5_audio.sh install
#                                      bash pi5_audio.sh test    # Pi 4 から音が出れば成功
# Pi 4 の IP が違う場合:              PI4_IP=x.x.x.x bash pi5_audio.sh install
# 解除:  systemctl --user disable --now mirs-audio  (その後再起動)

PI4_IP=${PI4_IP:-192.168.50.4}
PORT=4713
SINK=mirs_pi4

# Pi 4 へ送る出力先を作り、既定にして再生中の音も移す。
ensure() {
    pactl list short sinks | grep -qw "$SINK" && return 0
    timeout 2 bash -c "</dev/tcp/$PI4_IP/$PORT" 2>/dev/null || return 1
    pactl load-module module-tunnel-sink \
        "server=tcp:$PI4_IP:$PORT" "sink_name=$SINK" || return 1
    sleep 1
    pactl set-default-sink "$SINK" || return 1
    pactl list short sink-inputs | while read -r id _; do
        pactl move-sink-input "$id" "$SINK"
    done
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
Description=MIRS2601 audio sender (Pi 5)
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
test)
    pactl list short sinks | grep -w "$SINK" || { echo "$SINK がありません。LAN と Pi 4 側を確認: ping $PI4_IP"; exit 1; }
    paplay -d "$SINK" /usr/share/sounds/freedesktop/stereo/complete.oga
    ;;
*)
    echo "使い方: bash pi5_audio.sh install または test"
    exit 1
    ;;
esac
