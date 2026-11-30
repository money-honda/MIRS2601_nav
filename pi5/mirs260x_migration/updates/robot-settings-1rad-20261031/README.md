# 最新の更新版：旋回1rad/s・支柱除外4cm・人物停止1m（2026-10-31）

ユーザーの最新指定は **1rad/s（約57.3°/秒）** です。直前の60°/秒という指定を置き換えます。出力と実速度のすり合わせは今後行うため、校正済みにはしません。

Piは電源OFFのため、この更新は手元での作成・検証まで完了した状態です。Piへの適用と実機での確認は未実施です。先に用意した支柱除外・人物停止距離の未反映分も含め、今回の更新を一度適用すれば3つの依頼を反映できる構成です。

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

## 同時に反映する未適用分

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

39項目成功。実機・ROS通信を使わない手元の検証です。

- 左右のその場旋回指令が±1rad/s、出力側の上限も±1rad/sとなること。
- 粗旋回の時間が仮の1rad/sに基づき計算され、停止・LiDAR観測待ちへ移ること。
- 人物への向き合わせも±1rad/sとなること。
- スキャン異常、通信・指令の異常、後退禁止、ゼロ出力などの停止条件を維持すること。
- 支柱の4cm境界内外、人物への1m停止と停止後の再発進禁止を確認。

PythonとPowerShellの構文も確認済みです。Pi側の更新処理はまだ実行していません。

`changes.diff`：実機で最後に確認したファイルからの差分。`manifest.json`：確認用ハッシュと適用後に期待する値。`test-results.log`：検証結果。
