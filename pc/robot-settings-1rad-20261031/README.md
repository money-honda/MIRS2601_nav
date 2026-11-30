# 最新の更新版：旋回1rad/s・支柱除外4cm・人物停止1m（2026-10-31）

> 2026-11-01の後続作業で、直進指令を下限・上限とも0.10m/s、前進距離入力の仮比率を1.029461486230028へ調整しました。現在の直進設定と実測結果は隣の `straight-distance-calibration-20261101/README.md` を参照。このフォルダーの候補ソースと更新ZIPは、直進調整前の反映記録として保持しています。

ユーザーの最新指定は **1rad/s（約57.3°/秒）** です。直前の60°/秒という指定を置き換えます。出力と実速度のすり合わせは今後行うため、校正済みにはしません。

2026-11-01、ユーザーのPi起動連絡後に接続し、この更新をPiへ反映しました。支柱除外4cm・人物停止距離1m・旋回指令1rad/sの6ファイルと、動作中の停止判定・目的地移動の設定一致を確認済みです。走行は開始していません。実速度・人物への接近停止の走行試験は今後の課題です。

反映前に、走行指令の配信元0、左右出力0、正常な新しいスキャン、異常停止の保持なし、既存ファイルの版が想定と一致することを確認しました。Piでも39項目のテストに成功しました。反映後は静止状態で90組の元スキャンと処理後スキャンを照合し、範囲外の変更0・4本の支柱の円内に残った点0を確認。停止出力201件・ESP32診断107件もすべて出力0でした。

更新前のバックアップ：`/home/mirs2601/mirs260x_migration/backups/before-robot-settings-1rad-20261101-141321-361595.zip`。

PC側の反映記録：`deployment-status-20261101.json`、`deployment-verification-20261101.zip` と展開済みの同名フォルダー。記録ZIPのSHA256：`68b8a6a036179f88eda6f5f158a0a789da4bbf54fa64a102bce4bd6a6b92491c`。

## 旋回の設定

`/home/mirs2601/mirs260x_migration/tools/motion_settings.py`：

```python
MAX_ANGULAR_SPEED = 1.0
MIN_TURN_ANGULAR_SPEED = 1.0
```

左右のその場旋回は±1rad/sを指令します。停止指令は0です。直進中の小さな方向修正には、その場旋回の最低指令値を強制しません。

`/home/mirs2601/mirs260x_migration/tools/turn_settings.py`：

```python
COARSE_ESTIMATED_TURN_DEG_S = math.degrees(1.0)
FINE_ESTIMATED_TURN_DEG_S = math.degrees(1.0)
TURN_RATE_CALIBRATED = False
```

回転時間の仮計算値を、従来の52°/秒から約57.2958°/秒に変更します。実測に基づいた校正値ではありません。理論上の90°連続回転時間は約1.57秒です。実際の処理は最初に80%の72°分を約1.26秒指令し、停止して新しいLiDAR姿勢を待ち、残りを調整するため、全体の所要時間はこれより長くなります。

`/home/mirs2601/mirs260x_migration/tools/camera_approach/local_approach_settings.py`：

```python
angular_rps: float = 1.0
stop_distance_m: float = 1.0
```

人物への向き合わせも±1rad/s、0.1秒の旋回パルスを使います。設定値チェックの上限も1rad/sへ合わせます。人物の停止距離は先の依頼どおりLiDAR中心から反射面まで1mです。前進指令0.20m/s以下、時間上限3秒、確認専用モードと明示開始の仕組みは維持します。

ESP32の旋回最低PWMは左右60/255、共通上限100/255を維持し、ファームウェアは書き換えません。現在はエンコーダーを使わず出力を換算する方式のため、1rad/sという指令値で実機が必ず57.3°/秒になることは保証していません。現行の換算では1rad/sのその場旋回も最低PWM60が適用されます。実速度・左右差・短いパルスの校正は別途必要です。

## 同時に反映した変更

- 支柱4本：中心から半径4cmの円内の測定点を除外。後方ケーブル範囲、周囲50cmの停止判定を維持。
- 人物への接近：1.0m以下を検知したら停止し、多少の距離のずれを追い直さず終了。基準取得側でも1.0mの指定を受け付けるよう修正。

変更対象は `tools/` 以下の次の6ファイルです。

```text
self_filter_model.py
self_filter_config.json
motion_settings.py
turn_settings.py
camera_approach/local_approach_settings.py
camera_approach/visual_range.py
```

`candidate/tools/` の他のファイルは組み合わせの検証用の控えです。更新時には上書きしません。障害物停止ON/OFF・直進速度・エンコーダーの設定は、確認できた従来の状態を維持します。想定外の編集がPiで行われていれば、更新処理は上書きせず中止します。

## Pi起動後に適用する方法

2026-11-01に適用済みです。以下は実施した手順の控えです。現在のファイルへ再実行する必要はありません。

Piを通常どおり起動し、LiDARと走行画面を使える状態にしてください。目的地移動・人物接近を停止し、人物接近の確認専用ノードも終了した状態で、WindowsのPowerShellで実行します。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "C:\Users\money\.codex\.chatgpt-projects\g-p-6abde60f6878819188153300a7a7865d\outputs\robot-settings-1rad-20261031\Upload-Update.ps1"
```

SSHパスワードは求められたら入力します。ファイルには保存していません。

停止出力・新しい正常なスキャン・異常停止が保持されていないことを確認し、6ファイルのバックアップをPiの `backups/before-robot-settings-1rad-日時.zip` に保存します。その後、ファイルを書き換え、点群の除外処理・停止判定・目的地移動を再読み込みし、指令値と設定の一致、停止出力を確認します。

完了すると次の表示になります。

```text
Update verified: turning 1 rad/s; post masks 4 cm; person stop distance 1 m. No motion started.
```

LiDAR本体の処理・地図作成・ESP32通信は再起動しません。人物接近ノードの起動、移動開始、異常停止解除、地図リセットは行いません。実行結果はPiの `updates/robot-settings-1rad-20261031/apply-result.json` に保存します。確認に失敗した場合は目的地移動を停止し、新たな異常停止を自動解除しません。

先の `post-mask-40mm-20261031` と `person-stop-1m-20261031` の個別更新は、この更新に含まれます。今後はこの統合版を使ってください。旧個別版を適用済みでも、その確認済みファイルを受け入れます。

## 検証

39項目成功。PCとPiで実行した、実機走行・ROS通信を使わない検証です。

- 左右のその場旋回指令が±1rad/s、出力側の上限も±1rad/sとなること。
- 粗旋回の時間が仮の1rad/sに基づき計算され、停止・LiDAR観測待ちへ移ること。
- 人物への向き合わせも±1rad/sとなること。
- スキャン異常、通信・指令の異常、後退禁止、ゼロ出力などの停止条件を維持すること。
- 支柱の4cm境界内外、人物への1m停止と停止後の再発進禁止を確認。

PythonとPowerShellの構文も確認済みです。Pi側の更新処理は2026-11-01に実行成功。実際のROSスキャン・停止出力・ESP32の出力についても上記の静止観測で確認しました。人物接近ノードは起動せず、インストールした設定を別プロセスで読み込んで1m・1rad/sを検証しました。人物接近、指定角度への旋回、実速度校正の走行試験は未実施です。

`changes.diff`：実機で最後に確認したファイルからの差分。`manifest.json`：確認用ハッシュと適用後に期待する値。`test-results.log`：検証結果。
