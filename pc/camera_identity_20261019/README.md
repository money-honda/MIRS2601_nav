# カメラでの同一人物識別（走行なし）

元のperson_detect.pyは改変せず、Pose lite＋Faceによる検知を継続。
Face Landmarkerの既存ランドマークをSFaceの5点整列へ変換し、OpenCVのSFaceで顔特徴を抽出。
TensorFlow・DeepFace・JAX・追加の顔検出モデルは導入しない。
顔特徴・登録情報はこのプロセス内のRAMのみ。顔画像・特徴・名前はファイル保存せず、第三者サービスへ送信しない。映像と人物IDはユーザーのPCへSSH経由で配信する。
再起動で登録IDは消える。最大16人、登録待ち最大8候補。距離・走行処理は未接続。

顔を正面に向け、一定以上の大きさ・明るさ・鮮明さがある場合に照合する。
初回は3回の整合した照合後にP01等を割り当てる。再出現時は2回確認して同じIDへ戻る。
顔が隠れたとき、低い照合スコア、複数候補が近い場合、同じIDに複数人が一致した場合は本人未確認。
服の色や画面上の位置だけで同一人物とは断定しない。登録後の基準特徴は自動更新せず混入を避ける。
選んだ相手を見失っても、その相手の選択を保持して待機する。別の相手への自動変更なし。
顔識別の判定が常に正しいことを保証するものではなく、実機で交差・再入場・複数人の確認が必要。

確認画面 http://127.0.0.1:8870/ で人物IDのボタンを押して対象を選ぶ。
同じIDで戻ること、顔が隠れた時に未確認となることを確認する。
選択操作は走行を開始せず、解除もこのプレビュー内の選択だけに作用する。

Piのプロジェクトルートで起動:

```sh
MIRS_MODEL_DIR="$PWD/tools/camera_identity/assets" .venvs/camera-pose-20261019/bin/python tools/camera_identity/preview.py
```

前のプレビューは同時にUSBカメラを開かないよう停止する。
Python環境は既存のcamera-pose-20261019を使用。既存地図・LiDAR・ESP32・モーターは変更しない。
元の試験へ戻す場合はこのプロセスを終了してtools/camera_pose_trial/preview.pyを同じ環境で起動。

SFaceモデルの取得元・コミット・サイズ・SHAはassets/sface-provenance.json。
モデルはOpenCV Zooのface_recognition_sface_2021dec.onnx（FP32）、LICENSE-SFACEを同梱。
取得時のSHA256は0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79。
参考: https://github.com/opencv/opencv_zoo/tree/main/models/face_recognition_sface
公式例のcosine閾値0.363に対し、この試験では保守的に0.45・候補間差0.08と複数回の確認を使う。
0.30以上0.45未満は新規人物と即断せず不確実として扱う。実機での閾値調整が必要な場合がある。

モデルの再取得: 専用Python環境でpython fetch_identity_models.py。
確認: python -m unittest discover -s tools/camera_identity -p 'test_*.py' -v。
テストの顔特徴は人工的なベクトルだけ。モデル試験の画像は公開サンプルと人工画像だけ。
Piで19項目（元の7項目＋同一人物判定・対象選択9項目＋SFaceモデル・座標2項目＋接続状態1項目）が通過。
実顔でP01の登録と対象選択を確認。約49秒画面外へ出ても選択は変わらず、復帰後に同じP01を再確認できた。二人が同時に交差する実機試験は未実施。メモリのピーク約443MB。
