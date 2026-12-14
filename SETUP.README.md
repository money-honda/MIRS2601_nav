# Pi 5 の音声を Pi 4 から鳴らすセットアップ

音が出るのは Pi 4 だけなので、Pi 5 の音声を LAN ケーブル経由で Pi 4 へ送る。

```text
Pi 5(192.168.50.5) ── LAN ケーブル(直結) ──> Pi 4(192.168.50.4) ──> スピーカー
```

| 実機 | 実際に使われるディレクトリ |
| --- | --- |
| Pi 4(鳴らす側) | `pi4/audio-forward/` |
| Pi 5(送る側) | `pi5/audio-forward/` |

音関係の操作は `make sound <コマンド>` の形で実行する。使えるコマンドは `deps` `net` `install` `test`(Pi 5 のみ) `status` `uninstall`。

`make` は各 Pi のリポジトリ直下(一番上のディレクトリ)で実行する。Pi 4 か Pi 5 かは機種名から自動で判定する。判定できない場合は `make sound install PI=4` のように付ける。

`make` は各 Pi で、音を使うユーザーのまま実行する(`sudo make` にしない。管理者権限が必要な箇所はパスワードを聞かれる)。

## 1. ファイルとパッケージの準備

Pi がインターネットにつながる状態で行う。

1. このリポジトリ全体を、両方の Pi に `git clone`、USB メモリ、`scp -r` などでコピーする。自動起動はコピー先のファイルを参照するので、設定後は移動しない。
2. 両方の Pi で、リポジトリ直下に移動して実行する。

```bash
sudo apt install -y make
make sound deps
```

## 2. LAN ケーブルでつないで IP を設定する

Pi 4 と Pi 5 の LAN ポートをケーブルで直接つなぐ。すでに有線 LAN で IP が設定されている場合はこの手順を飛ばし、手順 3 以降の `make sound` のコマンドに `PI4_IP=Pi4の実際のIP` を付ける。

インターフェース名は `ip link` で確認する。`eth0` でない場合は `make sound net IFACE=名前`。

```bash
make sound net            # Pi 4 と Pi 5 の両方で実行
ping 192.168.50.4   # Pi 5 で実行し、応答があることを確認
```

`make sound net` は有線 LAN を固定 IP にする。そのポートを SSH やインターネット接続に使っている場合は切れるので、Pi の画面とキーボードで操作する。`nmcli` がない環境では netplan で同じ IP を設定する。

## 3. 音声の転送を設定する

```bash
# Pi 4(先に実行)
make sound install

# Pi 5
make sound install
make sound test           # 数秒待ってから。Pi 4 から完了音(チャイム)が鳴れば成功
```

以後は起動すると自動でつながる。ケーブルを抜き差ししても数秒で復帰する。

## うまくいかないとき

| 症状 | 確認すること |
| --- | --- |
| `mirs_pi4 がありません` | Pi 5 から `ping 192.168.50.4` が通るか。Pi 4 で `make sound status` が動作中か。`ufw` が有効なら 4713/tcp を許可する |
| テストは成功扱いなのに無音 | Pi 4 で `paplay /usr/share/sounds/freedesktop/stereo/complete.oga` が鳴るか。鳴らなければ `pactl list short sinks` でスピーカー名を調べ、`pactl set-default-sink 名前` |
| ブラウザーだけ無音 | Pi 5 の Chromium を再起動する |

## 解除

両方の Pi で実行する。固定 IP も消す場合は続けて `sudo nmcli con delete mirs-lan`。

```bash
make sound uninstall
```

## 注意

Pi 4 は指定した LAN 側の IP で、認証なしに音声を受け付ける。直結ケーブルでの使用を前提とし、共有 LAN につなぐ場合は認証を追加する。

# カメラを Pi 4 につなぎ、映像を Pi 5 へ渡す

Pi 5 の電流が足りないため、USB カメラは Pi 4 につなぐ。Pi 4 は映像(MJPEG 1920x1080・15fps)を再圧縮せずに LAN ケーブル経由で渡す。

```text
USB カメラ ──> Pi 4 ── LAN ケーブル(直結) tcp://192.168.50.4:8554 ──> Pi 5 の仮想カメラ
```

**Pi 5 では普通の USB カメラと同じに使える。** `/dev/v4l/by-id/mirs-pi4-camera-video-index0` として現れ、`cv2.VideoCapture('/dev/v4l/by-id/mirs-pi4-camera-video-index0')` などでそのまま開ける(`/dev/videoN` の番号は起動ごとに変わりうるので、このパスを使う)。複数のプログラムが同時に読める。映像は 1920x1080・15fps 固定(解像度の指定は効かない)。Pi 5 に SSH でログインすると、この案内と受信サービスの状態が表示される。

両方の Pi で一度だけ実行する(手順 2 の固定 IP が済んでいること。Pi 4 が先):

```bash
make camera-install   # Pi 5 ではパスワードを聞かれる。以後は起動時に自動で動く
make camera-status    # 動作確認。解除は make camera-uninstall
```

解像度・fps は `pi4/camera-forward/pi4_camera.sh` の `SIZE` `FPS`。

| 症状 | 確認すること |
| --- | --- |
| Pi 5 で仮想カメラを開けない | 映像が届いていない。Pi 4 で `ls /dev/v4l/by-id` にカメラがあるか、両方の `make camera-status`、Pi 5 から `ping 192.168.50.4` |
| 映像が止まった | ケーブルやカメラの抜き差し後は数秒で自動復帰する |
| Pi 5 の `journalctl -u mirs-pi4-camera` に `VIDIOC_G_FMT: Invalid argument` が続く | Pi 4 の再起動などで配信が途中で切れ、仮想カメラが固まった。受信サービスがドライバーを入れ直して自動で戻す(数秒)。Pi 5 で仮想カメラを開いたままのプログラムがあると戻らないので、それを止める |

Pi 4 は認証なしで映像を渡す。直結ケーブル専用。

### カメラの設定(明るさなど)は Pi 4 で変える

Pi 5 の仮想カメラからは明るさなどを変えられない(`cv2.CAP_PROP_BRIGHTNESS` などは効かない)。Pi 4 にログインして `v4l2-ctl` で変える。変更は映像にすぐ反映され、Pi 5 側の作業は要らない。

```bash
CAM=/dev/v4l/by-id/usb-EMEET_EMEET_SmartCam_S600_01.00.00-video-index0
v4l2-ctl -d $CAM -l                       # 変えられる項目と今の値
v4l2-ctl -d $CAM -c brightness=0          # 例: 明るさを既定値に戻す
```

このカメラで変えられるのは brightness(-64〜64、既定 0)、contrast、saturation、hue、gamma、white_balance_automatic だけで、露出やフォーカスは変えられない。明るい所がピンクに飛ぶときは brightness を下げる。カメラを抜き差しすると既定値に戻ることがあるので、そのときは `-l` で確かめる。

# USB 機器を Pi 4 に挿し、Pi 5 に直接挿したように使う(LiDAR など)

Pi 5 の電流が足りないため、LiDAR は Pi 4 に挿す。USB/IP で、Pi 5 からは直接挿したのと同じ機器・同じ `/dev/serial/by-id/...` に見える(使う側の設定は変えなくてよい)。カメラは対象外(上の「カメラを Pi 4 につなぎ…」の方式で送る)。

両方の Pi で一度だけ実行する(Pi 4 が先):

```bash
make usb-install   # パスワードを聞かれる。以後は起動時に自動で動き、挿すと数秒で Pi 5 に現れる
make usb-status    # Pi 4: 貸し出し中の機器 / Pi 5: つながっている機器
```

貸し出す機器は `pi4/usb-forward/pi4_usb.sh` の `DEVICES`(既定は LiDAR だけ)。追加するときは Pi 4 で機器を挿して `usbip list -l` でベンダー:製品を、`cat /sys/bus/usb/devices/<busid>/serial` でシリアルを調べ、`ベンダー:製品:シリアル` を足して `make usb-install` をやり直す。

| 症状 | 確認すること |
| --- | --- |
| Pi 5 に現れない | Pi 4 の `make usb-status` に機器があるか、Pi 5 の `make usb-status`、Pi 5 から `ping 192.168.50.4` |
| ケーブルや機器を抜き差しした、Pi 4 を再起動した | 機器は数秒で Pi 5 につながり直すが、`/scan` は止まったまま(LiDAR のノードが古いポートを掴んでいる)。下の「LiDAR の復旧」をする |

### 電源を入れる順(起動直後の注意)

LiDAR とカメラは Pi 4 が起動し終わってから Pi 5 に現れる(電源投入から数十秒)。両方同時に電源を入れた直後や、Pi 5 だけ先に起動したときは、`make up` が `lidar USB device missing` で失敗したり、仮想カメラから映像が来なかったりする。故障ではないので、Pi 5 で `make usb-status` に LiDAR が出るまで待ってからやり直す。Pi 5 が先に起動していても、Pi 4 が起動すれば両方とも自動でつながる(待つだけでよい)。

### LiDAR の復旧(`/scan` が止まったとき)

Pi 4 の再起動、LAN ケーブルや LiDAR の抜き差しのあとは、Pi 5 で次を実行する。走行中でないこと(ナビ停止・速度指令 0)を確かめてから、古いポートを掴んだ LiDAR ノードだけを起動し直し、新しい点群が届くことまで確認する。ロボットは動かない。

```bash
make usb-status   # LiDAR が Pi 5 に戻っていることを確認(数秒待つ)
cd ~/mirs260x_migration
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/tools/lidar-tailscale/fastdds.xml
python3 tools/mirs_command.py recover-view
```

`点群と地図表示の更新を確認しました。` と出れば完了。`ros2 topic hz /scan` で約 10 Hz を確認できる。「走行中は点群の再起動をしません」と出たら、画面の停止ボタンで止めてからやり直す。

Pi 4 は直結ケーブル(192.168.50.0/24)からの接続だけを受け付ける。
