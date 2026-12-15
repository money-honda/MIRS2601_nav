# Jetson にセンシング(LiDAR・SLAM・カメラ認識)を載せる

Jetson をロボットに載せ、LiDAR・USBカメラを Jetson に挿す。Jetson が常時、点群フィルター・SLAM・人物認識を動かし、Pi 5 は走行と安全(ESP32、エンコーダー、停止ガード、ナビ、`run.py`)だけを受け持つ。

```text
LiDAR ─┐                          DDS(ROS_DOMAIN_ID=90)                         ┌─ ESP32
カメラ ─┴─ Jetson 192.168.60.6 ══ /scan /scan_raw /map_dynamic /tf ══ Pi 5 192.168.60.5 ─┴─ モーター
   sllidar → self filter → slam_toolbox → dynamic_map     ガード・ナビ・odom・live_map_http(8768)・run.py
   camera_entry(顔・向き・追従) :8786 ──HTTP(/target-status, /face.jpg)──> Pi 5
```

**このコードは未実機検証**(Jetson に接続できない状態で作成)。下の確認手順を順に通すこと。IP(192.168.60.6)は仮置き。変えるなら `jetson/fastdds.xml`、`pi5/.../tools/lidar-tailscale/fastdds.xml`、`jetson/camera/run_camera.sh` の `LAN_IP`、`remote_sensing.flag` を揃える。

## 配線とネットワーク
- Pi 5 の LAN ポートは Pi 4(音声)で使用中。**スイッチ(ハブ)で Pi 4・Pi 5・Jetson を 192.168.60.0/24 につなぐ**(Pi 4 = .4、Pi 5 = .5、Jetson = .6 の固定IP)。
- 時刻を揃える(必須)。顔認識の撮影時刻を Pi 5 が 0.5 秒以内で判定し、TF も時刻で引くため、ずれると「映像が古い」扱いになる。Jetson を `chrony` のサーバー(`local stratum 10`、`allow 192.168.60.0/24`)、Pi 5 をそのクライアント(`server 192.168.60.6 iburst prefer`)にする。`chronyc tracking` の差が数 ms 以下であること。
- ストレス評価サーバー(Jetson 8443)の証明書は IP 固定。`stress_url` を `https://192.168.60.6:8443/` に変えるなら、`subjectAltName=IP:192.168.60.6` で証明書を作り直し、Pi 5 の `cert.pem` も差し替える。
- Pi 4 の `make usb-install` / `make camera-install` による LiDAR・カメラの転送は不要になる(`make usb-uninstall`、`make camera-uninstall`)。Pi 4 の音声はそのまま使う。

## Jetson の準備(1回)
```bash
git clone <このリポジトリ> ~/MIRS2601_nav && cd ~/MIRS2601_nav     # Pi 5 と同じブランチ
bash jetson/setup.sh       # カメラ用 venv・モデル取得・Docker イメージ作成(ROS 2 Jazzy は Docker 内)
sudo cp jetson/camera/mirs-camera.service /etc/systemd/system/ && sudo systemctl enable --now mirs-camera
sudo cp jetson/stress/mirs-stress.service /etc/systemd/system/ && sudo systemctl enable --now mirs-stress   # ストレス評価サーバー(~/stress/tls が要る)
docker compose -f jetson/compose.yaml up -d      # 以後は Jetson 起動時に自動(restart: unless-stopped)
```
Docker が無ければ先に入れ、`sudo usermod -aG docker,video $USER`。ユーザー名・場所が違えば `mirs-camera.service` を直す。

## Pi 5 を切り替える(Jetson の確認後)
```bash
echo 192.168.60.6 > ~/mirs260x_migration/tools/remote_sensing.flag
```
このファイルがあると、`make up` は LiDAR と SLAM を起動せずエンコーダー odom(`odometry_publisher`)・ガード・ナビだけを起動し、`recover-view` は Jetson からの点群・地図が届くかを確認するだけになり、`run.py` はカメラを Jetson(`:8786`)から読む。**消すと従来(Pi 5 単独)に戻る。** Pi 5 の `make up` が動作中なら一度止めてから。Jetson 側の再起動(地図リセット)は Jetson で `docker compose -f jetson/compose.yaml restart`。

## 確認手順(順に。走行はしない)
1. Jetson: `docker logs -f mirs-sensing` に sllidar のスキャンと slam_toolbox が出る。`systemctl status mirs-camera`、`curl -s 192.168.60.6:8786/target-status` が JSON を返す(Jetson 上でも可)。
2. Pi 5: `ros2 topic hz /scan`(約10Hz)、`ros2 topic echo --once /map_dynamic`、`ros2 run tf2_ros tf2_echo map base_link`(odom が動いていれば TF が出る)。
3. Pi 5: `make up`(ロボットは動かない)→ `python3 run.py --check` で顔・向きが出る。
4. 床に置く前に、停止ガードが Jetson 経由の `/scan` で効くこと(手を LiDAR の前に出して `front_stop`)と、Jetson の LiDAR を抜いたときに停止側へ倒れることを、台上で確認する。

## 制約
- カメラ認識は常に 1920x1080・顔追従つき(ストレス評価時の設定)で動く。`--search-only` でも同じ。
- 顔画像の LAN 公開は `jetson/camera/lan_gate.py` が `/target-status` と `/face.jpg` だけに絞る(本体 `preview.py` は従来どおりループバック専用)。LAN は直結・非公開の前提。
- `live_map_http`(8768)と地図UIは Pi 5 のまま。Jetson の SLAM が出す `/map_dynamic`・`/tf` を DDS で受ける。

## 自己フィルタ設定は Pi 5 と Jetson で同じにする
Pi 5 のガードは、LiDAR の元データ(`/scan_raw`)を自分の `self_filter_config.json` でフィルタし直し、Jetson が出す `/scan` と照合する。両者の `self_filter_config.json` と `navigation_policy.py`(後退の可否)が違うと「LiDARの元データと機体の除外処理後の点群が一致しません」でガードが走行を止める。変更したら両方に同じファイルを置き、Jetson は `docker exec mirs-sensing pkill -f scan_self_filter.py`(自動で再起動する。地図はリセットされない)。
