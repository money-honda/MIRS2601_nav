# MIRS2601 人物接近の試験

リポジトリ直下で実行する。ROS 2 の準備(`source` や `export`)は不要。

```bash
python3 run.py                       # 本番: ストレス推定 → 人探し・接近 → アンケート → ゲーム → 初期位置・向きへ戻る
python3 run.py --fake-approach       # 本番の流れで、接近の走行だけ省いて到着扱いにする
python3 run.py --drive               # 実機: 人を探し、顔向き2秒の確認後に接近。終わると10秒後に人探しへ戻る
python3 run.py --drive --require-arrival  # 実機: 接近を1回だけ行って終了
python3 run.py --check               # カメラだけの確認(走行しない)
python3 run.py --demo                # カメラなしの模擬
make approach ARGS="--skip-stress"   # 障害物停止ONの確認・LiDAR監視つきで接近
```

現場で変える設定はリポジトリ直下の `approach_settings.json`。`stop_clearance_m` は前方(正面から左右 `front_half_angle_deg` 度以内、既定30度)の停止距離(ロボット外縁からLiDARの最も近い点まで、0.5～5m)で、走行中に前方の点がこの距離まで近づくと停止して到着扱いになり、アンケートへ進む(`--stop-clearance` を付けるとそちらが優先)。前方以外は `side_stop_clearance_m`(既定0.30m、前方より短くする)まで近づくと停止するが、到着扱いにはせずアンケートへは進まない。ストレス評価は `stress_url`(評価サーバー、Jetson)・`stress_ca`(証明書)・`stress_token_file`(トークンのファイル。トークン自体はリポジトリに入れない)で指定する。`stress_url` を空にするか `--skip-stress` を付けるとストレス評価なしで接近する。コマンドの `--stress-url` などを付けた場合はそちらが優先される。ストレス評価を使うときは、ストレスを測った顔の人に接近する。その人のストレス判定(約2秒)が出た時点で、顔向きの合計が1秒あれば(2秒を待たずに)接近へ移る。`"require_high_stress": false` ならその値に関係なく接近し、`true` ならしきい値(`--stress-threshold`、既定66)以上と判定されたときだけ接近する。複数人が映っているときは待たずに、確認中の顔IDの人、次にストレスを測った顔IDの人、いなければ一番大きく映った顔の人を選ぶ。

本番(引数なし)の起動内容・前提(Jetsonへの転送、`STRESS_TOKEN`)と初期位置への帰還は [試験フォルダーのREADME](pi5/attention-look-around-20261121/README.md#本番の起動引数なし) を参照する。

停止位置はロボット外縁から0.70m(`--stop-clearance 0.5` などで変更)。カメラのプレビューは http://127.0.0.1:8786 。その他のオプションは `python3 run.py --help`。試験の中身と各オプションの詳細は [pi5/attention-look-around-20261121/README.md](pi5/attention-look-around-20261121/README.md)、リポジトリ全体の構成は [PROGRAMS.md](PROGRAMS.md)、Pi 4 からの音声と Pi 4 につないだカメラの映像は [SETUP.README.md](SETUP.README.md) を参照する。

「異常停止が保持されています」と出て接近しないときは、停止処理(ガード)が以前の異常(走行中のLiDAR遅れや走行指令の途切れ)で止まったままになっている。周囲を確認してから `make release` で解除する。

実機の走行は、動力と周囲、すぐに止める手段を現場で確認してから行う。止めるときは `Ctrl+C`。
