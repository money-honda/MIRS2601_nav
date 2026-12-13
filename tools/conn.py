#!/usr/bin/env python3
"""MIRS2601 の接続チェック。標準ライブラリだけで動く。

  Pi 5 で:      python3 tools/conn.py
  PC から:      ssh mirs2601@100.110.57.46 "python3 -" < tools/conn.py

上から順に確認し、上流が NG なら下流は「--」(未確認)にする。
最初の NG が「最初に直す場所」。終了コード: 0 = 全部 OK / 1 = NG あり / 2 = 確認不可のみ。
"""
import glob
import datetime
import os
import shutil
import socket
import subprocess
import sys

# ---- 接続先(実機の設定に合わせる) ----
PI5_IP = "192.168.50.5"
PI4_IP = "192.168.50.4"
AUDIO_PORT = 4713                  # Pi 4 の音声受信 (pi4/audio-forward)
USBIP_PORT = 3240                  # Pi 4 の USB/IP 受信 (pi4/usb-forward)
LIDAR_ID = "10c4:ea60"             # RPLIDAR (CP2102)
LIDAR_DEV_GLOB = "/dev/serial/by-id/*CP210*"
CAM_LINK = "/dev/v4l/by-id/mirs-pi4-camera-video-index0"
JETSON_IP = "100.64.96.104"        # ストレス評価サーバー (Tailscale)
JETSON_PORT = 8443
STRESS_CA = "/home/mirs2601/attention-stress-test-20261204/cert.pem"
STRESS_TOKEN = "/home/mirs2601/attention-stress-test-20261204/stress.token"

OK, NG, WARN, SKIP = "OK", "NG", "??", "--"
USE_COLOR = sys.stdout.isatty() and not os.environ.get("NO_COLOR")
COLORS = {OK: "32", NG: "31", WARN: "33", SKIP: "90"}


def run(cmd, timeout=5):
    """(終了コード, 出力)。コマンドがなければ None。"""
    if shutil.which(cmd[0]) is None:
        return None
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout
    except (subprocess.TimeoutExpired, OSError):
        return 1, ""


def tcp_open(host, port):
    try:
        socket.create_connection((host, port), timeout=3).close()
        return True
    except OSError:
        return False


def c_tcp(host, port, hint):
    if tcp_open(host, port):
        return OK, f"{host}:{port} に接続できた", ""
    return NG, f"{host}:{port} に接続できない", hint


def c_lan_ip():
    r = run(["ip", "-4", "-o", "addr"])
    if r is None:
        return WARN, "ip コマンドがない", ""
    if f"{PI5_IP}/" in r[1]:
        return OK, f"{PI5_IP} が設定されている", ""
    return NG, f"{PI5_IP} が設定されていない", "LAN ケーブルと固定 IP (SETUP.README.md 手順2: make sound net)"


def c_ping_pi4():
    flag = ["-n", "1", "-w", "2000"] if os.name == "nt" else ["-c", "1", "-W", "2"]
    r = run(["ping", *flag, PI4_IP])
    if r is None:
        return WARN, "ping コマンドがない", ""
    if r[0] == 0:
        return OK, f"Pi 4 ({PI4_IP}) に応答", ""
    return NG, f"Pi 4 ({PI4_IP}) に応答なし", "LAN ケーブル、Pi 4 の電源、Pi 4 の IP を確認"


def c_audio_sink():
    r = run(["pactl", "list", "short", "sinks"])
    if r is None:
        return WARN, "pactl コマンドがない", ""
    if "mirs_pi4" in r[1]:
        return OK, "Pi 4 のスピーカー (mirs_pi4) が見える", ""
    return NG, "mirs_pi4 が見えない", "Pi 5 で systemctl --user restart mirs-audio (Pi 4 の受信が先に動いている必要あり)"


def c_service(name, hint):
    r = run(["systemctl", "is-active", name])
    if r is None:
        return WARN, "systemctl コマンドがない", ""
    state = r[1].strip() or "不明"
    if state == "active":
        return OK, f"{name} は動作中", ""
    return NG, f"{name} が {state}", hint


def c_cam_link():
    if os.path.exists(CAM_LINK):
        return OK, "仮想カメラ (mirs-pi4-camera-video-index0) がある", ""
    return NG, "仮想カメラがない", "sudo systemctl restart mirs-pi4-camera。直らなければ Pi 4 の make camera-status"


def c_usb_attached():
    r = run(["usbip", "port"])
    if r is None:
        return WARN, "usbip コマンドがない", ""
    if LIDAR_ID in r[1]:
        return OK, f"LiDAR ({LIDAR_ID}) が Pi 5 に接続されている", ""
    return NG, "LiDAR が Pi 5 に来ていない", "Pi 4 の LiDAR の抜き差し・電源投入順。Pi 5 の make usb-status で確認"


def c_lidar_dev():
    names = glob.glob(LIDAR_DEV_GLOB)
    if names:
        return OK, f"{os.path.basename(names[0])}", ""
    return NG, "/dev/serial/by-id に LiDAR がない", "LiDAR の復旧は SETUP.README.md 「LiDAR の復旧」"


def c_stress_files():
    missing = [os.path.basename(p) for p in (STRESS_CA, STRESS_TOKEN) if not os.path.exists(p)]
    if not missing:
        return OK, "証明書とトークンのファイルがある", ""
    return NG, "ファイルがない: " + ", ".join(missing), "試験フォルダー (attention-stress-test-20261204) に cert.pem / stress.token を置く"


# (区分, 項目, 確認内容, 上流にする項目, 確認関数)
CHECKS = [
    ("Pi 5 本体", "lan_ip", "LAN の IP", [], c_lan_ip),
    ("Pi 4 へのLAN", "ping_pi4", "Pi 4 に ping が通る", ["lan_ip"], c_ping_pi4),
    ("音声 (Pi 4 のスピーカー)", "audio_port", "Pi 4 の音声受信口", ["ping_pi4"],
     lambda: c_tcp(PI4_IP, AUDIO_PORT, "Pi 4 で make sound status を確認 (mirs-audio と ufw)")),
    ("音声 (Pi 4 のスピーカー)", "audio_sink", "Pi 5 に Pi 4 のスピーカーがある", ["audio_port"], c_audio_sink),
    ("カメラ (Pi 4 → Pi 5)", "cam_svc", "Pi 5 の受信サービス", [],
     lambda: c_service("mirs-pi4-camera", "sudo systemctl restart mirs-pi4-camera")),
    ("カメラ (Pi 4 → Pi 5)", "cam_link", "Pi 5 の仮想カメラ", ["cam_svc"], c_cam_link),
    ("LiDAR (Pi 4 → Pi 5)", "usb_port", "Pi 4 の USB/IP 受信口", ["ping_pi4"],
     lambda: c_tcp(PI4_IP, USBIP_PORT, "Pi 4 の mirs-usb サービスを確認 (make usb-status)")),
    ("LiDAR (Pi 4 → Pi 5)", "usb_attached", "LiDAR が Pi 5 に来ている", ["usb_port"], c_usb_attached),
    ("LiDAR (Pi 4 → Pi 5)", "lidar_dev", "LiDAR のデバイスがある", ["usb_attached"], c_lidar_dev),
    ("Jetson (ストレス評価)", "jetson_port", "Jetson のサーバーに接続できる", [],
     lambda: c_tcp(JETSON_IP, JETSON_PORT, "Jetson で ~/stress/tls/start.sh が動いているか、Tailscale を確認")),
    ("Jetson (ストレス評価)", "stress_files", "証明書とトークン", [], c_stress_files),
]

NOT_CHECKED = [
    "Pi 4 のカメラ送信そのもの: 接続を試すと Pi 4 の送信が止まるため触らない。Pi 5 の仮想カメラで見る",
    "ROS の /scan 配信: ROS 環境が必要なため対象外。ros2 topic hz /scan で確認",
]


def paint(text, status):
    return f"\033[{COLORS[status]}m{text}\033[0m" if USE_COLOR else text


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    print(f"MIRS2601 接続チェック  実行: {socket.gethostname()}  {now}")
    print("=" * 60)

    results = {}
    details = {}
    last_group = None
    for group, key, title, deps, fn in CHECKS:
        if group != last_group:
            print(f"\n■ {group}")
            last_group = group
        blocked = [d for d in deps if results.get(d) in (NG, SKIP)]
        if blocked:
            status, detail, hint = SKIP, f"上流 ({blocked[0]}) が NG のため未確認", ""
        else:
            status, detail, hint = fn()
        results[key] = status
        details[key] = (title, detail, hint)
        print(paint(f"  [{status}] {title}: {detail}", status))
        if status in (NG, WARN) and hint:
            print(f"        -> {hint}")

    print("\n" + "=" * 60)
    first_ng = next((k for k in results if results[k] == NG), None)
    counts = {s: sum(1 for v in results.values() if v == s) for s in (OK, NG, WARN, SKIP)}
    print(f"結果: OK {counts[OK]} / NG {counts[NG]} / 確認不可 {counts[WARN]} / 未確認 {counts[SKIP]}")
    if first_ng:
        title, detail, hint = details[first_ng]
        print(paint(f"最初に直す場所: {title} ({detail})", NG))
        if hint:
            print(f"  -> {hint}")
    elif counts[WARN] or counts[SKIP]:
        print(paint("NG はなし。確認できなかった項目があります", WARN))
    else:
        print(paint("すべて正常に接続されています", OK))

    print("\n直接確認していないこと:")
    for note in NOT_CHECKED:
        print(f"  - {note}")

    if counts[NG]:
        return 1
    if counts[WARN] or counts[SKIP]:
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
