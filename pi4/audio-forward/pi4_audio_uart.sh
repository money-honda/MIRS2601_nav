#!/bin/bash
# Pi 4 側: Pi 5 から UART で届く Opus 音声を戻して Pi 4 のスピーカーから鳴らす。
# 配線と Pi 5 側の準備は pi5/audio-forward/pi5_audio_uart.sh の先頭を参照。
#
# 事前 (sudo, 1回だけ): sudo raspi-config nonint do_serial_cons 1   # シリアルのログイン画面を止める
#                       sudo raspi-config nonint do_serial_hw 0     # UART を有効にする
#                       sudo apt install ffmpeg   → 再起動
# 音を出すユーザー(sudo なし)で実行:  bash pi4_audio_uart.sh install
# 速度を変える場合:  BAUD=230400 bash pi4_audio_uart.sh install (Pi 5 側と同じ値)
# 解除:  systemctl --user disable --now mirs-audio-uart

DEV=${DEV:-/dev/serial0}
BAUD=${BAUD:-115200}

case "${1:-}" in
run)
    exec 3<>"$DEV" || exit 1
    stty -F "$DEV" "$BAUD" raw -echo -crtscts || exit 1
    while true; do
        printf R >&3                    # Pi 5 に Opus ヘッダから送り直させる
        timeout 0.3 cat <&3 >/dev/null  # 送り直す前の古いストリームの残りを捨てる
        # ponytail: Pi 5 側の再起動による途中のストリーム切り替えは ffmpeg の Ogg 連結対応に任せる。
        #           音が戻らない事例が出たら、一定時間無音なら ffmpeg を再起動する監視を足す。
        ffmpeg -nostdin -loglevel error -fflags nobuffer -probesize 32 -analyzeduration 0 \
            -f ogg -i pipe:0 -f s16le -ar 48000 -ac 2 - <&3 |
            pacat --playback --raw --format=s16le --rate=48000 --channels=2 --latency-msec=100
        sleep 1
    done
    ;;
install)
    for c in pacat ffmpeg; do
        command -v $c >/dev/null || { echo "先に: sudo apt install pulseaudio-utils ffmpeg"; exit 1; }
    done
    [ -w "$DEV" ] || { echo "$DEV に書けません。raspi-config の設定と dialout グループを確認"; exit 1; }
    mkdir -p ~/.config/systemd/user
    cat >~/.config/systemd/user/mirs-audio-uart.service <<EOF
[Unit]
Description=MIRS2601 audio receiver over UART (Pi 4)
After=pipewire-pulse.service pulseaudio.service

[Service]
Environment=DEV=$DEV BAUD=$BAUD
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
*)
    echo "使い方: bash pi4_audio_uart.sh install"
    exit 1
    ;;
esac
