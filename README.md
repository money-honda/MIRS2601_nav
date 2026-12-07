# MIRS2601 人物接近の試験

リポジトリ直下で実行する。ROS 2 の準備(`source` や `export`)は不要。

```bash
python3 run.py                       # 実機: 人を探し、顔向き2秒の確認後に接近。終わると10秒後に人探しへ戻る
python3 run.py --require-arrival     # 実機: 接近を1回だけ行って終了
python3 run.py --check               # カメラだけの確認(走行しない)
python3 run.py --demo                # カメラなしの模擬
make approach ARGS="--skip-stress"   # 障害物停止ONの確認・LiDAR監視つきで接近
```

停止位置はロボット外縁から0.70m(`--stop-clearance 0.5` などで変更)。カメラのプレビューは http://127.0.0.1:8786 。その他のオプションは `python3 run.py --help`。試験の中身と各オプションの詳細は [pi5/attention-look-around-20261121/README.md](pi5/attention-look-around-20261121/README.md)、リポジトリ全体の構成は [PROGRAMS.md](PROGRAMS.md)、Pi 4 からの音声は [SETUP.README.md](SETUP.README.md) を参照する。

実機の走行は、動力と周囲、すぐに止める手段を現場で確認してから行う。止めるときは `Ctrl+C`。
