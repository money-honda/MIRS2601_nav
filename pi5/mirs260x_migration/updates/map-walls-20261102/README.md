# 仮想壁 feature boundary

## 実装

- `tools/virtual_walls.py`: ROS 非依存の検証・map session 連動保存・revision・線分から地図セルへの変換。
- `tools/pin_nav_core.py`: 壁セルを経路グリッドの必須制約として適用。LiDAR 障害物停止設定が OFF でも壁は迂回し、機体半径ぶんのクリアランスを取る。
- `tools/pin_navigation.py`: loopback ナビ API に `GET /walls` / `POST /walls` を追加。線の更新は ROS command queue 上で行い、計画済み経路を消去。壁変更/地図 session 変更後の古い計画開始を拒否し、移動中に地図/壁 revision が変われば停止。
- `wall_editor.mjs`: 二点クリックの再利用可能な地図 UI 部品（描画、undo、clear、save/load hooks）。呼び出し側から map↔pixel 変換、描画更新、`request(method,path,body)` を渡す。

壁線 API の保存形式は `{"walls":[[[x1,y1],[x2,y2]],...]}`。座標は `map` frame のメートル単位。GET は `map_session`, `revision`, `walls` を返す。200 本まで、各線 0.05–100 m、座標 ±1000 m に制限。マップ session が変わると古い線は空として扱い、新 session で再保存するまで計画に入りません。

## 検証

`python3 updates/map-walls-20261102/test_virtual_walls.py` は永続化/session 分離と、障害物無視モードでも壁を跨がず迂回する経路を確認します。

## 適用状態

Python 本体/API のファイルは Pi 上の `tools/` に反映済みです。稼働中 ROS プロセスは再起動していないため、現在のサービスには未ロードです。ブラウザ UI 部品も現行画面へはまだ配線していません。既存 Windows proxy に `/walls` GET/POST を通し、明示的な「壁編集」モードから部品を呼び出す統合が残っています。物理走行は未実施です。
