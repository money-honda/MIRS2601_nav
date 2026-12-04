# 障害物回避OFF時の旋回空間エラー修正

ユーザーから、地図で「機体の周囲に旋回に必要な空間がありません」が出るため、障害物回避OFF時は出さないよう依頼。

確認時のPiは、設定ファイルと実行中の両方がまだOBSTACLE_STOP_ENABLED=Trueだった。今回は依頼されたOFF運用を反映し、速度上下限0.10m/s、エンコーダー不使用は維持した。

また、既存のOFF用グリッドでも、地図外周の膨張処理と開始セルの判定は残っていた。1セルの地図の端に現在位置がある入力で、ignore_obstacles=Trueでも同じ旋回空間エラーになることを修正前コードで再現した（edge-reproduction.json）。

## 変更

- tools/pin_nav_core.py: Gridの既定値は共通の障害物設定に従う。OFF時は障害物・地図外周の膨張を省略する。
- OFF時のplanは、入力の妥当性・目標距離・経路長の制限を確認してから、開始セルや目的地セルの空き判定を通さず直接経路を返す。segmentも有限な座標なら通過可能とするため、経路追従中に地図端の判定が復活しない。
- ON時の旋回空間・障害物判定は従来どおり。地図の作成、点群、障害物データ、表示は変更しない。
- tools/motion_settings.py: OBSTACLE_STOP_ENABLED=Falseを反映。停止状態を確認してreload-motionでguard/navだけを再起動した。
- 停止ボタン、通信・点群・位置情報異常による停止、目的地距離・実行時間の制限、後退禁止は維持。

## 検証と実機の結果

- 地図端、地図外、占有セル、未知セル、極小地図、明示設定と共通設定、ON時の停止、OFF時の距離・入力制限を検証する4試験にPC/Piで合格。
- 既存の設定・走行制御・速度・異常停止8試験にもPC/Piで合格。
- PiでOFF/上下限0.10の反映とguard/nav設定一致を確認。静止記録では左右出力・safe指令0、raw走行Publisher0。
- 実際のHTTP previewへ現在姿勢の前方25cmの目的地を渡し、2点の直接経路が成功。startは呼ばず、preview後はstopでキャンセルした。実走行は行っていない。
- LiDAR/filter/map/agentのPIDを維持。PCのPi転送・地図表示の両方で点群の更新を確認。

現在は障害物停止・回避OFF。再度地図で目的地を選び直して確認できる。ONへ戻す場合はPiのtools/motion_settings.pyのOBSTACLE_STOP_ENABLEDをTrueにし、停止状態でbash tools/mirs-command.sh reload-motionを実行する。

Piの変更前控えはbackups/before-off-grid-fix-20261027.zip。今回変更したのはpin_nav_core.pyとmotion_settings.pyの2ファイル。以前のmotion-settings-20261027はONが初期値だった時点の記録なので、現在値は本記録とfinal-status.jsonを参照する。
