# 添付person_detect.pyの実機試験（2026-10-19）

ユーザー提供のperson_detect.pyは改変せず保存。
SHA256: 1b9bb34ad6c1dd21e9aac7a553334e2dbb1e3aad90670bdcd4ddca0e9ac0c2e5

detector.pyは元ファイルのdetect()を直接呼ぶ確認画面用アダプター。
元のPose lite（最大3人）とFace（頭部ROIで1人ずつ）、visibility 0.5、min_face_px 60を使用。
NanoDetは併用しない。検知の枠は見えている骨格の範囲であり、同一人物の識別ではない。
水平画角70度は元コードの仮設定。体・顔の向きの符号と角度は実機での検証が必要。

実験用Python環境は .venvs/camera-pose-20261019（system-site-packages）。
MediaPipe 0.10.18（公式PyPIのPython3.12/aarch64 wheel）、absl-py2.1.0、flatbuffers24.3.25、
protobuf4.25.8、sounddevice0.5.1、sentencepiece0.2.0を専用環境へ配置。
NumPy1.26.4とOpenCV4.6.0はPiの既存ライブラリを使用。
このCPUのTasks試験ではJAXや別のOpenCVパッケージを追加しない。
公式モデルはfetch_models.pyで取得し、URL・サイズ・SHAをmodel-provenance.jsonへ記録する。

起動（Piのプロジェクトルート）:

```sh
MIRS_MODEL_DIR="$PWD/tools/camera_pose_trial/assets" .venvs/camera-pose-20261019/bin/python tools/camera_pose_trial/preview.py
```

同じUSBカメラを使う以前のプレビューを停止してから起動する。
Pi127.0.0.1:8770をPC8870へSSH転送し、http://127.0.0.1:8870/ を開く。
表示のためにOpenCVを使うが、検知本体は添付ファイルの処理。
メモリ表示は検知モデルと映像配信を含むこのプロセス全体の現在RSS・ピークRSS。
カメラ映像・顔・骨格・方向データはRAMだけで保持し、ファイル保存しない。
検証記録にはフレーム数・検知した人数の範囲・速度・メモリ量などの集計だけを残す。
ROSトピックへの発行、ESP32、LiDAR、モーター、走行処理はこのプレビューから起動しない。
元のROSノードの購読・発行部分の動作確認とは別の試験。

以前の人物検知に戻す場合は、このプレビューを終了して次を起動:

```sh
python3 tools/camera_preview/preview.py
```

出典: [MediaPipe PyPI 0.10.18](https://pypi.org/project/mediapipe/0.10.18/)。
モデルの取得先は添付ファイルに記載されたGoogleのmediapipe-models。
