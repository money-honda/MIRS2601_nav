# MIRS2601のプログラム

| 場所 | 内容 |
| --- | --- |
| リポジトリ直下 | 試験の起動口 `run.py`(本体は `pi5/attention-look-around-20261121/`)と `make approach` |
| `pc/` | PC側で作成したシステム統合、地図表示、人物認識、計測・調整用プログラム |
| `pi5/attention-look-around-20261121/` | Pi 5に配置した見回し試験版 |
| `pi5/system-integration-pi5-20261121/` | Pi 5に配置したセルフチェック統合とJetson接続用コード |
| `pi5/mirs260x_migration/` | Pi 5の走行・LiDAR・地図処理、ROS 2パッケージ、ESP32ファームウェア、実験用コード |
| `pi4/audio-forward/` | Pi 4側の音声受信(Pi 5の音声をPi 4のスピーカーで再生) |
| `pi5/audio-forward/` | Pi 5側の音声送信 |

Pi 5のコピーは2026年11月30日に取得した。ファイルの配置はPi 5のホームディレクトリからの相対パスで記録した。実機の構成や起動方法は各ディレクトリのREADMEを参照する。

走行用ROS 2コードとESP32ファームウェアには、Pi 5上の作業時点の変更が含まれる。取得元のリポジトリと確認したベースコミットは [mirs](https://github.com/mirs260x/mirs/commit/77d3504)、[mirs_msgs](https://github.com/mirs260x/mirs_msgs/commit/8106911)、[mirs_esp_pio](https://github.com/mirs260x/mirs_esp_pio/commit/bb3fb8e) である。

Pi 4 と Pi 5 の音声転送の接続手順は [SETUP.README.md](SETUP.README.md) を参照する。

外部依存の [micro-ROS-Agent](https://github.com/micro-ROS/micro-ROS-Agent/commit/7c93232) と [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2/commit/3430009) は、Pi 5で使われていたリビジョンを参照する。ビルド生成物、仮想環境、実行ログ、計測結果、地図、学習済みモデルは別途管理する。
