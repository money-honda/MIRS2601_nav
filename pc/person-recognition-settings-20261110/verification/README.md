# 人物認識の調整（2026-11-10）

Piへ反映済み。現在は緩めの設定。PC/Piの6項目試験に成功し、反映後のカメラlive・人物接近の確認専用モード・左右出力ゼロを確認した。今回、接近走行は開始していない。実人物での認識改善と接近の成功は未確認。

| 条件 | 従来／標準 | 現在／緩め |
|---|---:|---:|
| 顔の一致度の下限 | 0.45 | 0.40 |
| 他候補との差 | 0.08 | 0.05 |
| 新規登録に必要な回数 | 3 | 2 |
| 再確認に必要な回数 | 2 | 1 |
| 顔を照合できる横向き角度 | 35度 | 50度 |
| 顔の最小サイズ | 32px | 24px |
| 明るさの許容範囲 | 35〜235 | 25〜245 |
| 鮮明さの下限 | 25 | 15 |
| 接近時の顔の横向き／上下向き | 20度／25度 | 30度／40度 |
| 距離基準の確認 | 5回・1秒以上 | 3回・0.6秒以上 |
| 同時に検出する最大人数 | 3 | 1 |

人物消失、別ID、曖昧・重複した一致、無効な特徴ベクトル、古い画像・スキャンに関する停止条件は維持。画像の0.5秒制限は変更していないため、処理遅延による開始拒否は別途残る場合がある。顔画像や顔特徴のファイル保存は行っていない。モデル・距離停止1m・最大3秒・走行出力は変更していない。

## 後から変更する方法

Piの端末で実行する。設定値は `tools/camera_identity_approach/recognition_settings.json`、設定操作は隣の `recognition_settings.py`。

現在値を表示：

```bash
cd /home/mirs2601/mirs260x_migration
python3 tools/camera_identity_approach/recognition_settings.py show
```

標準へ戻す：

```bash
python3 tools/camera_identity_approach/recognition_settings.py profile standard
```

緩めへ切り替える：

```bash
python3 tools/camera_identity_approach/recognition_settings.py profile relaxed
```

項目ごとに変更する例（顔の一致度を0.42にする）：

```bash
python3 tools/camera_identity_approach/recognition_settings.py set face_match_threshold 0.42
```

一致度・確認回数・鮮明さの下限は小さいほど緩い。許容角度・基準測定中の幅比率は大きいほど緩い。変更操作は保存のみで、動作中の処理にはまだ反映しない。認識不能・複数候補・異常な値を無条件で許可する設定は用意していない。

停止状態で反映する：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/lidar-tailscale/fastdds.xml"
python3 updates/person-recognition-settings-20261110/reload_preview.py
```

この反映手順は、通常走行・人物接近が停止中で、人物接近が確認専用であることを確認する。カメラと確認専用の人物接近だけ再起動し、映像と左右出力ゼロを確認する。bridge・LiDAR・地図・通常ナビ・guard・ESP32を再起動せず、走行も開始しない。再起動するとRAM内の人物ID・選択はリセットされるので、対象を選び直す。

## 記録と担当範囲

本番変更は6ファイル：新規 `camera_identity_approach/recognition_settings.py` とJSON、および同フォルダーのidentity.py、face_identity.py、detector.pyと、camera_approach/visual_range.py。

新旧のハッシュと差分はmanifest.json、changes.patch。Pi上のdeployment.jsonに停止確認・設定値・バックアップを記録。バックアップは `/home/mirs2601/mirs260x_migration/backups/before-recognition-20261110-162254.zip`。共有ナビ・仮想壁・走行制限・画像鮮度処理・ESP32ファームウェアのハッシュ維持を確認。

PC/Piの試験は、設定の保存・再読込と不正値拒否、緩め／標準での一致度、複数回登録、人物消失、曖昧・重複した一致、無効な特徴、顔の向き・大きさと距離基準の取得を検証している。
