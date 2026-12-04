# Pi用Webカメラ人物検知（2026-10-19）

PiとUSB Webカメラだけで、映像内の人物を枠で表示するプレビュー。LiDAR・ESP32・ROSの起動は不要。
走行処理への接続はなく、カメラ映像・顔・人物情報をファイルへ記録しない。最新のJPEGと検知結果だけをRAMで保持する。
チームの顔識別・ストレス評価プログラムは変更していない。このプレビュー自体は人物の個人識別や距離測定をしない。

Piで起動:

```bash
cd /home/mirs2601/mirs260x_migration
python3 tools/camera_preview/preview.py
```

PCから接続:

```powershell
ssh -L 127.0.0.1:8870:127.0.0.1:8770 mirs2601@100.110.57.46
```

中継中にPCのブラウザで <http://127.0.0.1:8870/> を開く。
PiのHTTPは127.0.0.1:8770だけで待ち受ける。USBカメラがない場合は待機し、接続後に再試行する。
表示が1秒以上古ければ画像と人数を無効化する。一時停止ボタンはブラウザの表示のみを停止する。
検知を終了するにはPiの起動ターミナルでCtrl+C。自動起動サービスは追加しない。

## モデルと出典

OpenCV ZooのNanoDet（人物クラスのみ表示）を使用。
公式の`nanodet.py`とモデルは未改変。Apache-2.0のライセンス全文は`LICENSE-NANODET`。
参考実装: <https://github.com/opencv/opencv_zoo/tree/main/models/object_detection_nanodet>
モデルSHA256: `4b82da9944b88577175ee23a459dce2e26e6e4be573def65b1055dc2d9720186`。
取得したコミット・全ファイルの取得元URLとSHAは`model-provenance.json`に保存。

検証用のbasketball1.pngはOpenCV公式サンプル画像。ユーザーのカメラ画像ではない。
画像のライセンスは`assets/LICENSE-TEST-IMAGE`。実カメラでの検出率は照明、距離、遮蔽、画角に左右される。

初回にモデルを取得する場合: `python3 fetch_assets.py`。OpenCVとNumPy以外のAIライブラリは使わない。
`python3 test_preview.py`は公開画像・黒画像・座標変換・古い映像の無効化・HTTPを確認し、USBカメラを開かない。
