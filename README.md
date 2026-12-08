# MIRS2601 プログラム一覧

[Pi 4からPi 5へカメラとLiDARをつなぐ手順](SENSORS.md)

| 機能 | GitHubで参照する場所 |
| --- | --- |
| 発表会の統合（接近 → セルフチェック → ゲーム） | [起動手順](pi5/system-integration-pi5-20261121/README.md#発表会用pi-5) · [統合サーバー](pi5/system-integration-pi5-20261121/server.py) |
| 人探し・接近 | [単体試験の手順](pi5/attention-look-around-20261121/README.md#発表会用の接近プログラム) · [新版の起動スクリプト](pi5/attention-look-around-20261121/approach-v2.sh) · [旧版](pi5/attention-look-around-20261121/run.py) |
| セルフチェックとゲーム | [単体起動](pi5/system-integration-pi5-20261121/survey_games.py) · [画面とゲーム本体](pi5/system-integration-pi5-20261121/content/) · [画面制御](pi5/system-integration-pi5-20261121/web/) |
| ストレス推定（別試験） | [Jetsonとの接続手順](pi5/system-integration-pi5-20261121/README.md#jetsonでのストレス推定) |
| 走行・LiDAR・地図処理 | [Pi 5の走行環境](pi5/mirs260x_migration/) · [機体制御](src/MIRS2601_robot_control/) · [ナビゲーション](src/navigation/) |
| ESP32 | [ファームウェア](pi5/mirs260x_migration/firmware/) |
| PC用ツールと過去の試験 | [PC用プログラム](pc/) · [Pi 5の実験・調整履歴](pi5/mirs260x_migration/updates/) |

ディレクトリ単位で探す場合は [プログラムの配置説明](PROGRAMS.md)、[Pi 5の全フォルダー](pi5/)、[ROS 2の全パッケージ](src/) を参照してください。

---

## リポジトリ直下にある人探し・接近試験の手順

既存のセルフチェックや走行設定とは別の試験版。人物認識カメラの一時IDが1人に確定し、その人の連続した新しい画像で5秒間こちらを向いていた場合に接近条件が成立する。顔の向きで判断する。

顔向きの角度は既存の `gaze_settings.json` の左右・上下の上限を使用。対象が変わる、別の人が映る、顔をそらす、画像が途切れると5秒の計測を0からやり直す。同じ画像の再読込は加算しない。採用する判定は撮影から0.5秒以内。顔画像・顔特徴はこの試験から記録しない。

## カメラなしの模擬と、カメラだけの確認

Pi 5に置く試験フォルダーを使用する。カメラ未接続でも、左右の探索旋回と5秒の判定を模擬できる。

```bash
cd /home/mirs2601/attention-look-around-20261121
python3 run.py --demo
```

探索旋回だけを模擬する場合は `python3 run.py --demo --search-only` を実行する。実機で探索旋回だけを行う場合は、下記のROS 2環境で `python3 /home/mirs2601/attention-look-around-20261121/run.py --drive --search-only` を実行する。人物を確認した時点、または最大2往復の探索を終えた時点で終了する。

USBカメラをつないだ後は、次のコマンドで判定を確認する。カメラが見つかるまで待機し、見つかったら人物認識カメラを8786番ポートで起動する。この試験のカメラ処理だけ最大3人を検出する設定で動作する。5秒に達したことを表示して終了する。先に別のアプリがUSBカメラを使用している場合は終了させる。

```bash
python3 run.py
```

## 実走行の試験

実機の動力と周囲、すぐに止める手段を現場で確認してから、既存ROS 2環境を読み込み、`--drive` を指定する。新しいカメラ画像で人が映っていない状態が続き、LiDARで旋回範囲の空きを確認できたら、右・左・中央付近へ短く向きを変える。各旋回の間は約1秒停止し、最大2往復で停止して待つ。人物が映る、映像が古くなる、LiDARで空きを確認できなくなる場合は旋回を止める。人物が映った場合は、旋回を止めてから5秒の確認に入る。

```bash
cd /home/mirs2601/mirs260x_migration
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/tools/lidar-tailscale/fastdds.xml
python3 /home/mirs2601/attention-look-around-20261121/run.py --drive
```

既存の停止処理・LiDAR測距・旋回と前進の制御を使う。本体の障害物停止がONで、出力ゼロと既存走行の非稼働を確認できてから待機を始める。5秒経過後に顔の方向でLiDARが一つの距離候補を確認し、対象の反射を安定して追跡できるときに接近する。最大20秒。試験では外縁から少なくとも1.10m相当を停止判定に使い、既存の設定距離が大きい場合はそちらを使う。実際の最終距離は走行時に測る。

接近中に顔をそらす・映像が途切れる・人物または反射を見失う・障害物判定になると、その試行を停止する。到着・中止後に再度試す場合はプログラムを起動し直す。`Ctrl+C` でも終了できる。

模擬試験では5秒判定、古い画像の排除、対象切替と中断、LiDAR条件が成立するまでの待機、中断後の再発進防止を確認した。実機のUSBカメラ、LiDAR、ESP32を用いた走行は別途検証する。
