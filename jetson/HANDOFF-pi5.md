# Pi 5 側への引き継ぎ(Jetson 移行 2026-12-15 時点)

構成と原理は `jetson/README.md`。ここは「いまどこまで済んでいて、Pi 5 側で何をするか」だけを書く。

## 現状

| 項目 | 状態 |
|---|---|
| Jetson のコンテナ `mirs-sensing`(sllidar / scan フィルタ / slam_toolbox / dynamic_map / lidar_reference_frame) | 起動済み。LiDAR 認識 OK(S/N 5FACEC8F…、DenseBoost 10Hz) |
| Jetson のカメラ認識 `mirs-camera`(systemd、192.168.60.6:8786) | 起動済み。Pi 5 から `/target-status` が返ることを確認 |
| LAN | Pi 5 の USB-LAN アダプタ `enx68e1dcc58f15` = 192.168.60.5/24 ↔ Jetson `end0` = 192.168.60.6/24。ping 双方向 OK(約1ms) |
| Pi 5 の `eth0` | 192.168.50.5/24 のまま(Pi 4 用。触らない) |
| Pi 5 のコード | `~/mirs/MIRS2601_nav-M3-J` を M3-J の 746b6ea に更新済み(detached HEAD) |
| `remote_sensing.flag`(中身 `192.168.60.6`) | clone の `pi5/mirs260x_migration/tools/` と `~/mirs260x_migration/tools/` に作成済み |
| **未確認** | DDS で `/scan` `/map_dynamic` `/tf` が Pi 5 から見えるか / chrony / 走行・ガード動作 / `run.py` 経由のカメラ取得 |

リンクは 192.168.50.0/24 ではなく **192.168.60.0/24**(eth0 と同じ帯域だと経路が衝突するため)。

## Pi 5 側でやること

1. **chrony**(sudo が必要。Pi 5 はパスワード要るので人が実行): `sudo apt install chrony`、`server 192.168.60.6 iburst prefer` を追加。Jetson 側は `local stratum 10` と `allow 192.168.60.0/24`(Jetson は未導入)。`chronyc tracking` の差が数 ms 以下であること。ずれるとカメラの 0.5 秒判定と TF が壊れる。
2. **DDS 設定**: Pi 5 の ROS 2 を `pi5/mirs260x_migration/tools/lidar-tailscale/fastdds.xml`(whitelist に 192.168.60.5、peer に 192.168.60.6)で起動する。`FASTRTPS_DEFAULT_PROFILES_FILE` と `ROS_DOMAIN_ID=90`、`RMW_IMPLEMENTATION=rmw_fastrtps_cpp` を揃える。
3. **起動は clone 側のコードで**。`~/mirs260x_migration/tools` は git 管理外の古い複製で `remote_sensing.py` が無く、フラグが効かない。`mirs_command.py` / `view_startup.py` / `run.py` は clone のものを使う。
4. 起動後の確認(`jetson/README.md` の確認手順も参照):
   - `ros2 topic list` に `/scan` `/map_dynamic` が出る、`ros2 topic hz /scan` が約10Hz
   - `mirs_command.py status` が「lidar/map/camera: Jetson」を表示する
   - `curl 192.168.60.6:8786/target-status` が JSON を返す
   - 前方障害ガード(Pi 5 の `front_obstacle_stop`)が Jetson の `/scan` で止まる(**要現場確認**)
5. 走行(`--drive`)は現場で人が見ているときだけ。

## 元に戻す(Pi 5 を従来構成にする)

`remote_sensing.flag` を2か所とも削除すれば、Pi 5 は従来どおり自分で LiDAR/地図/カメラを起動する(その場合 Pi 4 の USB/IP とカメラ転送を使う)。

## ハマりどころ(今回踏んだもの)

- **`sface-constant-inputs.onnx` が git に無い**。Jetson の `updates/camera-approach-resume-20261031/` に置かないと `MODEL_ERROR FileNotFoundError` でカメラが空になる。元は Pi 5 の `~/mirs260x_migration/updates/camera-approach-resume-20261031/`。新しい Jetson では手でコピーする。
- **NetworkManager の接続名**: Jetson の `end0` は `mirs-lan`(192.168.60.6)で管理。Pi 5 用のコマンド(`Wired connection 1` を 192.168.60.5 に)を Jetson で打つと IP が入れ替わる。実行前にホスト名を確認する。
- **ケーブル**: 両端 NO-CARRIER のときは挿し直し。USB-LAN アダプタは 100Mbps で足りる。
- **sudo**: Jetson は NOPASSWD、Pi 5 は不可。NetworkManager の変更も Pi 5 では権限不足になる。
- **Pi 5 のディスク**: 空きがほぼ無い(`~/mirs260x_migration/maps` が大きい)。一時ファイルは `/dev/shm`。
- **ssh**: Git Bash の `ssh` は Pi 5 に届かないことがある。PowerShell から `C:\Windows\System32\OpenSSH\ssh.exe`。ネストした引用符は崩れるので、スクリプトを scp して `bash` で実行する。
- Docker ビルドは `docker build --network host`(compose の build では bridge が外に出られない)。`jetson/setup.sh` がやる。
- ストレス判定サーバーの証明書は IP 固定。`stress_url` を LAN の IP にするなら 192.168.60.6 を SAN に入れて作り直す。

## アクセス

- Pi 5: `mirs2601@100.110.57.46`(Tailscale)/ 192.168.60.5
- Jetson: `mirs2601@100.64.96.104`(Tailscale、鍵 `~/.ssh/id_ed25519_jetson`)/ 192.168.60.6
- Jetson のログ: `docker logs -f mirs-sensing`、`journalctl -u mirs-camera -f`
- Jetson 側の再起動: `cd ~/MIRS2601_nav && docker compose -f jetson/compose.yaml restart`、`sudo systemctl restart mirs-camera`
