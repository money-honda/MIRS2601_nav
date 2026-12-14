#!/bin/bash
# Pi 5 側: Pi 5 の音声を Opus 64kbps に圧縮し、UART で Pi 4 へ送る (LAN 版 pi5_audio.sh の代わり)。
#
# 配線: Pi5 GPIO14(TX, ピン8) → Pi4 GPIO15(RX, ピン10)
#       Pi5 GPIO15(RX, ピン10) ← Pi4 GPIO14(TX, ピン8)   (Pi 4 からの「送り直して」合図用)
#       GND 同士 (ピン6)。3.3V 信号なので 5V ピンには繋がない。
# 事前 (sudo, 1回だけ): /boot/firmware/config.txt に dtparam=uart0=on を足して再起動
#                       sudo apt install ffmpeg
#                       groups に dialout が無ければ: sudo usermod -aG dialout $USER (再ログイン)
#
# 音を出すユーザー(sudo なし)で実行:  bash pi5_audio_uart.sh install
#                                      bash pi5_audio_uart.sh test    # Pi 4 から音が出れば成功
# 速度・音質を変える場合:  BAUD=230400 BITRATE=96k bash pi5_audio_uart.sh install (Pi 4 側も同じ BAUD)
# LAN 版に戻す:  systemctl --user disable --now mirs-audio-uart
#                pactl unload-module module-null-sink; bash pi5_audio.sh install

DEV=${DEV:-/dev/ttyAMA0}
BAUD=${BAUD:-115200}
BITRATE=${BITRATE:-64k}
SINK=mirs_uart

# 送信用の出力先を作り、既定にして再生中の音も移す。
ensure_sink() {
    pactl list short sinks | grep -qw "$SINK" ||
        pactl load-module module-null-sink "sink_name=$SINK" rate=48000 channels=2 >/dev/null ||
        return 1
    pactl set-default-sink "$SINK" || return 1
    pactl list short sink-inputs | while read -r id _; do
        pactl move-sink-input "$id" "$SINK"
    done
}

# 出力先の音を Opus に圧縮して UART (fd 3) へ流し続ける。無音も送るので回線は常に流れている。
# constrained VBR: 64k を大きく超えない (115200baud の実効は約 92kbps)。
stream() {
    parec -d "$SINK.monitor" --raw --format=s16le --rate=48000 --channels=2 --latency-msec=20 |
        ffmpeg -nostdin -loglevel error -f s16le -ar 48000 -ac 2 -i - \
            -c:a libopus -b:a "$BITRATE" -vbr constrained -frame_duration 20 -application audio \
            -f ogg -page_duration 20000 -flush_packets 1 - >&3
}

case "${1:-}" in
run)
    exec 3<>"$DEV" || exit 1
    stty -F "$DEV" "$BAUD" raw -echo -crtscts || exit 1
    set -m  # 背景ジョブを独立したプロセスグループにして、parec と ffmpeg をまとめて止める
    while true; do
        ensure_sink || { sleep 5; continue; }
        stream &
        # Pi 4 から 1 バイトでも来たら、受信側が途中から聞いているのでヘッダから送り直す。
        while kill -0 %% 2>/dev/null; do
            timeout 5 head -c1 <&3 >/dev/null && break
        done
        kill %% 2>/dev/null
        wait
    done
    ;;
install)
    for c in pactl parec ffmpeg; do
        command -v $c >/dev/null || { echo "先に: sudo apt install pipewire-pulse pulseaudio-utils ffmpeg"; exit 1; }
    done
    [ -w "$DEV" ] || { echo "$DEV に書けません。dtparam=uart0=on と dialout グループを確認"; exit 1; }
    # LAN 版と同時に動くと既定の出力先を取り合うので止める。
    systemctl --user disable --now mirs-audio 2>/dev/null
    pactl unload-module module-tunnel-sink 2>/dev/null
    mkdir -p ~/.config/systemd/user
    cat >~/.config/systemd/user/mirs-audio-uart.service <<EOF
[Unit]
Description=MIRS2601 audio sender over UART (Pi 5)
After=pipewire-pulse.service pulseaudio.service

[Service]
Environment=DEV=$DEV BAUD=$BAUD BITRATE=$BITRATE
ExecStart=/bin/bash "$(realpath "$0")" run
Restart=always

[Install]
WantedBy=default.target
EOF
    systemctl --user daemon-reload
    systemctl --user enable mirs-audio-uart
    systemctl --user restart mirs-audio-uart
    # ログインしていなくても起動時に動かす
    loginctl enable-linger "$USER" || echo "必要なら: sudo loginctl enable-linger $USER"
    ;;
test)
    pactl list short sinks | grep -w "$SINK" || { echo "$SINK がありません: systemctl --user status mirs-audio-uart"; exit 1; }
    paplay -d "$SINK" /usr/share/sounds/freedesktop/stereo/complete.oga
    ;;
*)
    echo "使い方: bash pi5_audio_uart.sh install または test"
    exit 1
    ;;
esac
