# 右一周の時間補正：Pi反映待ち

実測は1回目343°、2回目344°。平均343.5°。どちらも右回り・角速度指令1rad/s・一周分の名目指令時間2π秒、PWMは左+60／右−60だった。2回目の停止出力ゼロも確認済み。

ユーザーの「この二回を基に調整」に基づき、一周の時間を `2π × 360 / 343.5 = 6.584997701847602秒`（約6.59秒）へ補正する候補を準備した。指令時間の倍率は約1.0480倍。角速度指令は−1rad/s。補正は実測した条件である右360°・角速度指令1rad/sに適用する。通常の目的地旋回・左回転・短い旋回の校正はこの候補の対象外。

実際の角度をその場で測定する機能ではなく、床・負荷・バッテリー残量による変化は残る。特に測定時にバッテリー残量が低下していたため、再充電後の確認が必要。

Piのバッテリー残量低下によるシャットダウン予定の連絡を受け、Piへの反映を中止した。**PCで準備・検証済み、Piは従来の約6.283秒のまま。** 誤送信された `pkill -INT -x sllidar_node` は実行していない。追加の回転・シャットダウン操作も送信していない。

変更対象は `tools/timed_rotation.py` のみ。`test_timing.py` はROS不要で、二回の測定からの補正、出力の維持、補正時間後のゼロ、未測定条件、制御遅延による終了と時間上限を確認する。

次回Pi起動後、現行ソース・PWM設定・静止出力・センサー・異常停止ラッチなしを確認し、バックアップ後に `apply_update.py` を実行する。ナビゲーションだけを再起動し、停止出力を再確認する。更新スクリプトから走行を開始せず、異常停止も解除しない。

Pi用コマンド（このフォルダーを `updates/full-rotation-20261101/timing-adjustment` に転送した後）：

```bash
cd /home/mirs2601/mirs260x_migration
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/lidar-tailscale/fastdds.xml"
python3 updates/full-rotation-20261101/timing-adjustment/apply_update.py
```

更新スクリプトの実機動作と、補正後の走行は未確認。
