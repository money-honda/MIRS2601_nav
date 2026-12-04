# 旋回速度を共通パラメータで変更

2026-10-29。ユーザーの依頼によりPiへ適用。設定ファイルに旋回角速度の上限を追加し、0.50rad/sを設定した。

## 今後の変更方法

Pi側の `/home/mirs2601/mirs260x_migration/tools/motion_settings.py` にある次の1行を変更する。

```python
MAX_ANGULAR_SPEED = 0.50  # rad/s
```

操作はPiのSSH画面で次の順番。機体の移動を画面の停止ボタンで終了してから反映する。

```bash
cd /home/mirs2601/mirs260x_migration
nano tools/motion_settings.py
```

保存・終了は `Ctrl+O` → `Enter` → `Ctrl+X`。

```bash
bash tools/mirs-command.sh reload-motion
```

これでナビ側と出力ガード側の両方へ同じ上限を反映する。ESP32の再書き込みは不要。値は有限の正数とし、0や負数、NaN/無限大、文字列は受け付けない。

これは角速度の上限であり、旋回時の最低出力ではない。向きの差が小さくなると従来どおり減速する。0.50rad/sの純旋回なら現在の換算で計算PWMは左29.775・右28.7825（整数設定値29/28）。実際の回転速度や始動を保証する値ではない。

## 変更箇所

- `motion_settings.py`：MAX_ANGULAR_SPEED、検証、設定ID計算へ追加。
- `navigation_policy.py`：共通設定として公開。
- `pin_nav_core.py`：固定±0.25rad/sを共通パラメータへ置き換え。
- `front_obstacle_stop.py`：固定±0.30rad/sを同じパラメータへ置き換え、状態にも値を掲載。
- `pin_navigation.py`：旋回の空間確認と状態表示にも同じパラメータを使用。

前進上下限0.30m/s、障害物停止OFF、エンコーダー不使用、後退禁止は維持。方向誤差0.25radによる前進開始の判定、停止判定、通信やセンサー異常時の停止は変更していない。PWM上限100・換算係数を含むESP32ファームも変更なし。

## 検証・保存物

PCとPiの両方で13件のテスト成功。左右の旋回、0.30を超える指令の出力ガード通過、共通パラメータによる上下両方向の制限、不正値拒否、設定ID不一致での拒否、既存の異常時停止と地図保持を確認。

Piで停止出力とナビ非activeを確認してから5ファイルを置き換え、`reload-motion` 成功。反映後はナビとガードの設定ID一致、旋回上限0.50rad/s、停止中の出力0を確認。モーターを動かす実機試験は行っていない。

最後の読取確認はsafe62件・診断11件・ガード状態62件。左右の指令・PWMはすべて0、raw publisher0、safe publisher1。証拠ZIPのSHA256は `34dff0472a2dcc23041baa0e81185a0c381fcace2994d41d6fc43b1491c29096`。調査用SSH78853を終了し、既存の表示接続は操作していない。

- `before.zip` / `before/`：今回の開始時点のソースと設定。
- `candidate/`：今回適用したソースとテスト用の依存ファイル。
- `change.diff`：5ファイルの変更内容。
- `test_motion_settings.py`：実際のナビ・ガード関数を使用する確認。
- `evidence.zip` / `pi-verification/`：反映後のソース、状態、停止出力、Piでのテスト・反映記録。
- Pi側変更前バックアップ：`/home/mirs2601/mirs260x_migration/backups/before-angular-settings-20261029.zip`。
- Pi側作業・検証記録：`/home/mirs2601/mirs260x_migration/updates/angular-settings-20261029/`。
