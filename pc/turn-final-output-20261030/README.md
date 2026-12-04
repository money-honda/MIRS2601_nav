# 向き合わせ終盤の旋回出力下限（2026-10-30）

Piへ反映済み。目標方向に近づいたとき、その場旋回の出力が小さくなりすぎることを防ぐため、旋回指令の下限を追加した。実際のモーター速度や始動に必要な出力を測定した値ではなく、エンコーダーなしでの暫定設定である。

## 確認した現象

直近の試行では角速度指令が0.75→0.4415→0.2674→0.2612rad/sへ下がり、その後は約0.2612rad/sのまま向きが変わらず、利用者が停止していた。旧式は角度差×0.9の比例指令のため、目標方向へ近づくほど指令が小さくなっていた。

この時点の角度差は約0.290rad（16.6度）。既存の、その場旋回から前進へ移る条件は0.25rad（14.3度）なので、前進へ移る直前の旋回中に停滞していた。

## 変更した設定

Piの `/home/mirs2601/mirs260x_migration/tools/motion_settings.py`：

```python
MAX_ANGULAR_SPEED = 0.75
MIN_TURN_ANGULAR_SPEED = 0.50
TURN_IN_PLACE_THRESHOLD_RAD = 0.25
HEADING_TOLERANCE_RAD = 0.02
```

- `MIN_TURN_ANGULAR_SPEED`：その場旋回中の角速度指令の下限。0.0にすると下限を無効化する。上限以下の値にする。
- `MAX_ANGULAR_SPEED`：角速度指令の上限。今回の反映直前の0.75rad/sを維持した。
- `TURN_IN_PLACE_THRESHOLD_RAD`：この角度差より大きければ前進せず、その場で向きを合わせる。既存の0.25radを変数へ移した。
- `HEADING_TOLERANCE_RAD`：これ未満の角度差では角速度指令を0にする。既存の0.02radを変数へ移した。

下限はその場旋回にだけ適用する。前進中の小さな向き補正は従来の比例指令を使う。到着・停止・入力異常を下限で非ゼロへ置き換える処理は行わない。

既存の車輪間隔と出力換算係数で計算すると、0.261rad/sの純旋回は左右約15/255、0.50rad/sは左29/255・右28/255に相当する。これは計算値であり、PWMの実波形や実測速度ではない。これで必ず回り出すことを保証するものではなく、荷重・床・バッテリー状態によって実機調整が必要になる。

直進速度0.20〜0.30m/s、PWM上限100/255、障害物停止OFF、後退禁止、エンコーダー不使用の設定は維持した。ESP32への書き込みは行っていない。

## 変更する方法

Piで設定ファイルを編集する。

```bash
cd /home/mirs2601/mirs260x_migration
nano tools/motion_settings.py
```

保存後、画面の移動を停止し、次を実行する。

```bash
bash tools/mirs-command.sh reload-motion
```

`0 <= MIN_TURN_ANGULAR_SPEED <= MAX_ANGULAR_SPEED` が必要。角度は `0 < HEADING_TOLERANCE_RAD < TURN_IN_PLACE_THRESHOLD_RAD <= pi` が必要。不正な値・NaN・無限大は反映前に拒否する。

## 検証

ローカルとPiで、同じ14項目の制御テストに合格。報告された終盤の停滞条件、左右の旋回、上限、到着・向き一致時のゼロ出力、前進中の微調整、下限0による従来式への復帰、不正設定・不正角度の拒否を確認した。

Piでは停止状態で設定を反映。ナビゲーションと停止保護の設定識別値の一致と、両輪への停止出力を確認。実際に旋回する走行試験は行っていない。

設定識別値：`414043791d168235d5fc3c69416092e7a4272d57256ff85ba6f847cddcfc9f2e`

Piの変更前バックアップ：

`/home/mirs2601/mirs260x_migration/backups/before-turn-minimum-20261030-233049-832281.zip`

Piの検証結果：

`/home/mirs2601/mirs260x_migration/updates/turn-final-output-20261030/package/apply-result.json`

変更した本番ファイルは `motion_settings.py`、`navigation_policy.py`、`pin_nav_core.py`、`pin_navigation.py`、`front_obstacle_stop.py` の5つ。後ろ2つは新しい設定の状態表示を追加したもの。停止保護に出力下限を強制する変更は行っていない。

ナビゲーションを再起動したため、以前の目的地は自動再開しない。画面から改めて目的地を設定する。地図・LiDAR処理はリセットしていない。
