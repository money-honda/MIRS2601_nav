# 最新：LiDARのみの追従（2026-10-18）

カメラを使わない追従モードを追加。`MIRS-Person.cmd lidar-demo`でPiなしのデモ、`lidar-node`でROSプレビュー。詳しくは[LIDAR_FOLLOW.md](LIDAR_FOLLOW.md)。以下はカメラを組み合わせる接近モードの説明で、この機能も残している。

# 人物への接近：ローカル作成版（2026-10-17）

チームのカメラプログラムが選んだ人物のID・顔の位置・顔の向きを受け取り、2D LiDARの脚候補と対応付け、その人の約1m手前まで近づくプログラム。

Piへの接続・配置・起動・実機走行は行っていない。既存のpolicy 5、地図画面、ESP32ファームウェア、共有リポジトリの原本は変更していない。

## Piなしで試す

Python 3.10以上が必要。以下はこのフォルダーで実行する。demo/testは標準ライブラリだけを使い、カメラ・ROS・ネット接続・モーター指令を使わない。

```powershell
python run_person_approach.py demo
python run_person_approach.py test
```

親の`outputs`フォルダーからは、次の短縮コマンドも使える。引数なしはdemo。WindowsのPythonランチャーが使えなければ、このPCのCodex同梱Pythonへ切り替える。

```powershell
.\MIRS-Person.cmd demo
.\MIRS-Person.cmd test
```

デモは仮想カメラと仮想LiDARで「人物ID 7を固定→手前へ接近→停止」を実行し、`demo-result.json`へ保存する。別人・見失い・本人未確認・古いデータで停止する例も含む。ここで表示する人物・距離は模擬データである。

## 実装した動作

- 開始操作後、本人確認済みの同じ人物がこちらを約0.6秒向いており、3枚以上の異なる画像と脚の対応を確認できたらIDを固定する。顔の向きは初期値で左右/上下20度以内。身体全体の向き・厳密な視線の判定ではない。
- 固定後は顔の向きだけで対象を選び直さない。ただし顔が検出され本人であることを確認できる必要がある。完全に背を向ける等で顔識別を失えば停止する。
- LiDARの隣接点をまとめ、脚の大きさの候補2つを組み合わせる。画像内の顔の方向と一致し、前回の地図上の位置から飛びすぎない候補を選ぶ。人物IDと脚の対応が曖昧な場合は停止する。
- カメラの取付位置・向き・内部パラメータを使い、脚候補の方向を画像の顔と照合する。LiDARはスキャン時刻のTFで機体座標へ変換し、その時刻の機体姿勢で地図座標へ変換する。
- 対象までの距離から1mを引いた位置を移動先とする。人が移動すれば経路を更新する。到着範囲は約10cmで、脚の見えている表面を使うため、人の中心までの実距離にはずれがある。到着後は停止し、次の開始操作まで追い直さない。
- 接近は前進のみ、最大10cm/s。旋回上限0.25rad/s。従来の地図・経路計算・50cmの進行側確認・30cmの周辺保護・四角い機体の旋回判定・独立した障害物停止を利用する。対象者の脚も生点群の障害物判定から除かない。
- カメラ/本人確認/スキャンは原則0.5秒以内、カメラとスキャンの時刻差は0.2秒以内。PCとPiの時計が合わなければ停止する。中継は古いデータの時刻を書き換えない。
- 別ID、カメラの再起動、対象の飛び、脚の対応不明、欠測、データ異常で停止し、顔が再び見えただけでは再発進しない。対象選択は開始操作からやり直す。
- policy 5の位置情報・SLAM更新監視、連続120秒の移動不能停止を維持。人物の確定待ちは10秒、全体の接近時間は20分まで。他の走行指令と同時には開始しない。

脚の検出は**形状による候補抽出**であり、実環境で学習・評価済みの人物検出器ではない。椅子の脚、脚の重なり、服装、複数人の前後重なり等について実測で調整・評価する必要がある。LiDARの走査面が脚を通る高さであることも必要。

## チームのカメラプログラムとの接続

参照した公開ソース：
<https://github.com/maki235719/MIRS2601_mental-detect/blob/main/peroson_detect.py>

取得した参照のSHA256：`d87bab2c215c99c86f8c5bf3c6cd41f46ba08b7de890c347d33a4ed665edea5f`

### 公開版用の起動ラッパー

```powershell
python run_person_approach.py camera --source "C:\作業フォルダー\MIRS2601_mental-detect\peroson_detect.py"
```

実際に動いているカメラ側の完全なフォルダーを指定する。公開ファイルは`config.py`をimportするため、そのファイルとモデル・ライブラリ等が必要。今回の参照ファイル単体をこのコマンドで実行できるとは限らない。

`camera_runner.py`は構文を確認して、人物ID更新とフレーム処理に結果出力のフックを追加してからメモリ上で実行する。原本ファイルは上書きしない。版が変わって挿入場所を確認できなければ起動を拒否する。

同じフレームで顔埋め込みの一致を確認した場合だけ、その顔の矩形と角度を出力する。IDの切替待ち中に前のIDが残っているだけでは本人確認済みにしない。顔ランドマーク形状だけによる識別フォールバックも接近の許可にしない。画像・顔埋め込み・ストレス評価値は走行側へ送らない。

### メンバー側の最新版から直接出力する場合

既に複数人から一人を固定している版では、その選択結果を`camera_target_output.TargetOutput`へ渡す方が保守しやすい。

```python
from camera_target_output import TargetOutput
target_output = TargetOutput("person-target.json")

# 選択中の人物の解析結果が確定した時点で呼ぶ。
target_output.write(
    stamp=capture_unix_seconds,
    identity_stamp=identity_confirmed_unix_seconds,
    person_id=selected_id,
    bbox=[face_x, face_y, face_width, face_height],
    image_width=image_width,
    image_height=image_height,
    head_yaw_deg=head_yaw_deg,
    head_pitch_deg=head_pitch_deg,
    detected=True,
    identity_confirmed=selected_person_matches_this_frame,
)
# 見失った場合はすぐ無効化。検出が止まった場合も受信側で期限切れになる。
target_output.lost(image_width, image_height)
```

この例は接続位置を示すためのもので、`write`直後に毎回`lost`を呼ぶものではない。顔の矩形は反転・拡大前の画像のピクセル値、角度は度、時刻は撮影時点のUnix秒に統一する。受信側は送信プロセスのセッションID・連番も確認する。

`person-target.json`は原子的に置き換える。ファイルを受信した時刻で撮影時刻を上書きしない。ROS中継は同じPCのWSLからWindows側のこのファイルを読む構成。

## ROSへの接続（Pi起動後の手順、今回は未実行）

既存のROS Jazzy・domain90・Fast DDS/Tailscaleの環境を設定する。PCのWSL側で、Windowsと同じ`person-target.json`を指定して中継する。

```bash
python3 run_person_approach.py bridge --input /mnt/c/実際の保存先/person-target.json
```

Pi側に配置する場合は、ZIP内のフォルダー構造のまま、`pin_navigation.py`等が`person_approach/`の親にある状態にする。Piで既存のLiDAR・地図・Agent・guardを起動した後、まずプレビューのみで確認する。

```bash
python3 person_approach/run_person_approach.py node --config person_approach/person_approach_config.example.json
ros2 service call /person_approach/arm std_srvs/srv/Trigger '{}'
ros2 topic echo /person_approach/status
ros2 service call /person_approach/stop std_srvs/srv/Trigger '{}'
```

通常起動は`/cmd_vel`のpublisherを作らず、移動先と予定速度だけを表示する。プレビューも現在のセンサーと地図が必要なので、PiがOFFの現在は`demo`を使う。

実測用設定はexampleを別名でコピーして編集する。`fx_px`と`cx_px`は画像を歪み補正した状態の値を使い、画像サイズも一致させる。カメラの機体中央に対するx（前）/y（左）/yaw（左回り正）、正面を向いた顔の角度も測る。歪みが大きい場合は撮影側で補正する。**example内の値は仮の値で、今回実測していない。**

実走行モードは、実測した設定で`calibrated: true`にした上で`--enable-motion`を明示し、さらに開始サービスを実行した場合だけ動作する。起動しただけでは走行しない。

```bash
python3 person_approach/run_person_approach.py node --config person_approach/person_approach_config.measured.json --enable-motion
```

`/person_target`は送信元1つのみを許可する。異常停止が保持されている場合は従来どおり原因を確認して解除する。人物モードは新しい対象情報の到着を入力の生存確認として使い、地図画面のピン移動用heartbeatは利用しない。停止は専用サービス、物理停止ボタン、モーター電源で行える。

## ファイルと検証

| ファイル | 役割 |
|---|---|
| `person_target.py` | データ検証・脚候補・対応付け・一人への固定・接近先 |
| `camera_target_output.py` | メンバー側から使う結果出力API |
| `camera_runner.py` | 公開版向けの検証付き起動ラッパー |
| `person_target_bridge.py` | ファイル→ROSの中継 |
| `person_navigation.py` | プレビューと明示開始式の接近走行 |
| `person_approach_demo.py`・`synthetic_scene.py` | Piなしの模擬デモ |
| `run_person_approach.py` | まとめて起動する入口 |

ローカル単体31件、ROSメッセージを使う出力保護試験5件が通過。domain92・ループバック限定の同一プロセス複数ROSノードで、実際のguardと接近制御を接続し、プレビュー非走行・接近到着・10cm/s上限・見失い停止・ID変更停止・SLAM更新途絶停止を確認した。

WSLでの別プロセス間ROS試験は発見/受信が安定せず未完了。同一プロセスでの結合試験に切り替えて確認している。試験環境の負荷によってカメラの0.5秒期限が切れて停止した例もあり、走行の停止条件は緩めずに、接近先の初期経路探索を0.1秒へ制限し、停止時のカメラ経過時間と処理時間を記録するようにした。PC→Piの実通信、実カメラのAI推論、実LiDARによる脚認識精度、実機の接近と停止距離は未確認。

再試験（PCのROS Jazzyを設定したWSL上）：

```bash
python3 ros_person_control_unit.py
python3 ros_person_approach_test.py
```

これらは実機domain90を使わない。カメラの原本、保存地図、既存プログラムを変更しない。
