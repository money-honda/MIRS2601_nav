# 機体半径・対人距離の設定

## 状態

利用者の明示的な許可後、2026-11-16 16:46にPiへ本番反映済み。
停止出力ゼロと非走行を確認し、バックアップ後に停止・ナビ処理のみ再読み込み。
処理間の機体寸法一致、ナビ非走行、反映後の出力ゼロを確認。走行は実施していない。
バックアップ: `/home/mirs2601/mirs260x_migration/backups/geometry-settings-20261116-164648/`
記録: Piの `updates/geometry-settings-20261116/deployment.json`。

## 設定ファイル

Pi上の設定ファイル:
`/home/mirs2601/mirs260x_migration/tools/robot_shape_settings.json`

```json
{
  "robot_radius_m": 0.375,
  "human_clearance_m": 0.625
}
```

- `robot_radius_m`: base_linkの中心から機体外縁までの半径。単位m。
- `human_clearance_m`: 機体外縁から、追跡中の人のLiDAR反射位置まで空ける距離。単位m。
- 接近の停止判定距離は2値の合計。初期値では中心から1.0mとなり、従来の顔向き接近版の停止判定値を維持。
- 例: 半径0.375、対人距離0.5なら中心から0.875mで停止判定。
- 対人距離の適用先は独立した顔向き接近テスト `updates/gaze-approach-test-20261113/`。
- 半径は共通の機体形状に適用し、地図移動・周囲障害物判定でも同じ値を使用。
- 従来の周囲停止半径0.5mと余裕0.03mは別の制約として維持。周囲障害物停止ONでは対人距離に達する前に止まる場合がある。
- LiDAR反射の位置・制御遅延・惰性により、実測した最終距離と設定値には差が出る。実走行での距離確認は未実施。

## 設定を編集した後

人物接近テストと通常走行を停止してから編集する。
設定の確認だけを行うには、Pi作業ディレクトリで次を実行する。これは走行を起動しない。

```bash
python3 tools/robot_shape_settings.py
```

停止・ナビ処理への機体寸法の読み直し:

```bash
cd /home/mirs2601/mirs260x_migration
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/tools/lidar-tailscale/fastdds.xml
python3 tools/mirs_command.py reload-motion
```

上記は出力ゼロと停止状態を確認してから停止・ナビ処理のみを再読み込みする。走行を開始しない。
人物接近は次回の新規起動で対人距離を読み込む。既存の起動コマンドを使用する。

設定が実行中に変わった場合は停止し、処理間で機体寸法が一致しない場合は走行開始を拒否する。
半径0.1〜1.5m、対人距離0.1〜3.0m、合計0.65〜4.5mの範囲を検証し、未指定・未知の項目・非数値・NaN等を拒否する。
合計の下限は現在の追跡範囲に基づく制限であり、設定した距離の安全性を保証する値ではない。

## 反映に含むもの

共通機体形状、停止処理、ナビゲーションの設定一致確認、人物接近テストの停止距離計算を変更する。
共有のナビファイルは実機から取得した最新ハッシュの一致を反映直前に確認し、最小差分だけ適用する。
カメラの顔向き45/50度・判定有効時間1.2秒、明度表示、ESP32、地図、LiDAR設定、仮想壁機能は変更しない。
反映前に出力ゼロと非走行を確認し、バックアップを作成。反映後も出力ゼロを確認する。
