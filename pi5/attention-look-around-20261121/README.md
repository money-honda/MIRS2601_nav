# 起動、人探し、2秒確認、接近の試験

## 本番の起動(引数なし)

`python3 run.py` を引数なしで実行すると本番の流れになる。`make -C ~/mirs260x_migration up` で足回りを起動(起動済みなら再利用)し、統合サーバー(`../system-integration-pi5-20261121/server.py --mode bench --enable-stress --enable-approach`)とストレス中継(`stress_relay.py`)を起動して、ChromiumでPi 5の画面(`http://127.0.0.1:8794/`)を開く。流れは ストレス推定 → 人物探索・接近 → アンケート → ゲーム選択。`Ctrl+C` で全体を終了する。

- Pi 5のデスクトップのターミナルでも、SSHからでも実行できる。SSHの場合もPi 5の画面(デスクトップ)に、ブラウザーの枠やタブのない全画面(キオスク)で開く。別のChromiumが開いていても専用のプロファイルで別に起動し、終了時に閉じる。画面には待機の顔(`standby.html`)を常に表示し続け、セルフチェックとゲーム選択はその上に重ね、ゲームは全画面で開く。開始ボタンはなく、起動するとすぐセッションを始め(同意画面なしでストレス測定・カメラ起動)、終了して初期位置へ戻るたびに次のセッションを始める。測定で人を確認できなかったときはセルフチェックに進まず、次のセッションに移る。画面はスリープしないようにする(Screen Wake Lock)。動作中はUbuntu(GNOME)の通知バナー・ロック画面・Superキーのアクティビティ画面・ホットコーナー・アニメーション・Dock・デスクトップアイコン・タイル補助・トレイアイコン・更新通知を止め(gsettings、終了時に元へ戻す。強制終了した場合は再度起動してCtrl+Cで終了すると戻る)、ブラウザーはWaylandのウィンドウで全画面にし、5秒ごとに確認して閉じていれば開き直す。ストレス推定はリポジトリ直下の `approach_settings.json` の `stress_url`・`stress_ca`・`stress_token_file` で指定したJetsonのHTTPSサーバー(`~/stress/tls/start.sh`、8443番)へ中継が直接送る。SSHの転送は不要。サーバーと中継の間のトークンは毎回自動で作る。
- `stress_url` が空の場合は、従来どおりJetsonへの転送(`127.0.0.1:8800`)を使う。どちらもない場合は警告を出し、ストレス推定は失敗扱いで接近せずにアンケートへ進む。
- 起動時に地図上の位置と向きを記録し、セッションが終わるたび(ゲーム終了・ゲームを選ばない・中止・時間切れ)に、既存のナビ(`make up` で起動する8767番)でその位置へ走って戻り、向きを合わせる。位置は0.25m、向きは10°以内なら動かない。向きは時間指定の旋回(未校正)を地図の向きで確かめながら最大3回まで直す。戻れなかった場合は理由を表示して待機を続ける。戻っている間に次のセッションを始めないこと。
- 接近の走行を省いて残りを確認する場合は `python3 run.py --fake-approach`。
- 統合サーバーはこのフォルダーの `run.py --drive --require-arrival` を起動する(リポジトリのままの配置で動く)。

以下は試験用のモード(`--demo`・`--drive`・`--observe`)。

既存のセルフチェックや走行設定とは別の試験版。人物認識カメラの一時IDが1人に確定し、その人が合計2秒間こちらを向いていた場合に接近条件が成立する。顔の向きで判断する。

顔向きの角度は既存の `gaze_settings.json` の左右・上下の上限を使用。対象が変わる、別の人が映る、顔をそらす、画像が途切れても、1.5秒以内の見失いは続けて見ているものとして加算し、それより長く見失うと加算を一時停止し、同じ人の顔向きを再確認したら続きから数える。同じ画像の再読込は加算しない。採用する判定は撮影から0.5秒以内。顔画像・顔特徴はこの試験から記録しない。

## 起動音

`run.py` を起動すると(`--demo` 以外)、Pi 4のスピーカーから 完了音(チャイム)が鳴る。LANケーブルの接続と [音声転送の設定](../../SETUP.README.md) が必要。つながっていなくても試験は続く。

## カメラなしの模擬と、カメラだけの確認

Pi 5に置く試験フォルダーを使用する。カメラ未接続でも、左右の探索旋回と2秒の判定を模擬できる。

```bash
cd /home/mirs2601/attention-look-around-20261121
python3 run.py --demo
```

探索旋回だけを模擬する場合は `python3 run.py --demo --search-only` を実行する。実機で探索旋回だけを行う場合は、下記のROS 2環境で `python3 /home/mirs2601/attention-look-around-20261121/run.py --drive --search-only` を実行する。人物を確認した時点、または最大2往復の探索を終えた時点で終了する。

USBカメラをつないだ後は、次のコマンドで判定を確認する。カメラが見つかるまで待機し、見つかったら人物認識カメラを8786番ポートで起動する。この試験のカメラ処理だけ最大3人を検出する設定で動作する。2秒に達したことを表示して終了する。先に別のアプリがUSBカメラを使用している場合は終了させる。

```bash
python3 run.py --observe
```

## 実走行の試験

リポジトリ直下で `make approach`(引数は `ARGS="--skip-stress"` のように渡す)。接近のコードはこのリポジトリの `pi5/mirs260x_migration` から読み込む。ROS 2環境・ログ・カメラのモデル、稼働中のサービスと共有する設定(`motion_settings.py`・`robot_shape_settings.json`・`self_filter_config.json`・`encoder_runtime.json`)は `--root`(既定 `/home/mirs2601/mirs260x_migration`)のものを使う。

実機の動力と周囲、すぐに止める手段を現場で確認してから、既存ROS 2環境を読み込み、`--drive` を指定する。新しいカメラ画像で人が映っていない状態が続き、LiDARで旋回範囲の空きを確認できたら、右・左・中央付近へ短く向きを変える。各旋回の間は約1秒停止し、最大2往復で停止して待つ。人物が映る、映像が古くなる、LiDARで空きを確認できなくなる場合は旋回を止める。人物が映った場合は、旋回を止めてから2秒の確認に入る。

```bash
cd /home/mirs2601/mirs260x_migration
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/tools/lidar-tailscale/fastdds.xml
python3 /home/mirs2601/attention-look-around-20261121/run.py --drive
```

既存の停止処理・LiDAR測距・旋回と前進の制御を使う。本体の障害物停止がONで、出力ゼロと既存走行の非稼働を確認できてから待機を始める。2秒経過後に顔の方向でLiDARが一つの距離候補を確認し、対象の反射を安定して追跡できるときに接近する。最大20秒。試験では外縁から少なくとも0.70m相当(`--stop-clearance` で変更)を停止判定に使い、既存の設定距離が大きい場合はそちらを使う。実際の最終距離は走行時に測る。

接近以外を確認する場合は `--drive --fake-approach` を付ける。探索旋回・2秒確認・ストレス評価・認識音までは通常どおり動き、接近条件が成立した時点でLiDARの距離確認と前進を行わずに「到着」として扱う(到着の2回チャイム、10秒後の人物探索への復帰も通常どおり)。

接近中に顔をそらす・映像が途切れる・人物または反射を見失う・障害物判定になると、その試行を停止する。到着・中止後に再度試す場合はプログラムを起動し直す。`Ctrl+C` でも終了できる。

模擬試験では2秒判定、古い画像の排除、対象切替と中断、LiDAR条件が成立するまでの待機、中断後の再発進防止を確認した。実機のUSBカメラ、LiDAR、ESP32を用いた走行は別途検証する。

## ストレス評価をしてから接近する

流れは、人探しの旋回 → 人物を確認して停止 → 顔の周辺画像を評価サーバーへ送り続ける → 一定時間の平均がしきい値以上なら接近(顔向きの確認とLiDARの条件も必要)。しきい値未満なら停止したまま次の区間を測る。区間は約2秒。サーバーと通信できない場合は接近しない。

送る画像は元の撮影フレームから顔を中心に切り出した720×720のJPEG(品質95、1MB以下)。画像とトークンはHTTPSで暗号化して送る。画像は評価サーバーに渡るため、対象者の同意を得てから使う。

### 評価する人の顔の追従

`--stress-url` を指定すると、カメラは1920×1080で取得する。人物が映って確定したら(複数人が映っている場合は、確定した顔のうち最も大きく映る=近い1人だけを選ぶ)、その人の顔の周辺だけを元の解像度で処理して追い続ける。3秒間顔を確認できなければ解除し、全体の検出に戻る。追従中は5フレーム続けて見失うまで画面全体を調べないため、**後から映った別の人には気づかない**。カメラが1920×1080に対応しない場合は `--stress-capture 1280x720` を指定する。

サンプル写真の人物を縮小してPi 5の検出器に入力した測定では、追従前(1280×720、全体検出)は元の距離の約1.5倍まで安定して認識し、最初の確定(1920×1080、全体検出)は約2.5倍、確定後の追従は約4.2倍まで認識した。実カメラでの距離は別途測定する。

### 評価サーバーのGPUと顔識別(Jetson AGX Orin、JetPack 7)

検出器の仮想環境で次を実行すると、顔識別がinsightface(buffalo_l)になり、`stress_server_tls.py` が感情認識と顔識別をGPUで動かす。

```bash
venv/bin/pip install insightface==2.1
venv/bin/pip uninstall -y onnxruntime onnxruntime-gpu
venv/bin/pip install --no-deps onnxruntime-gpu==1.32.0
```

insightfaceなどを入れ直すとCPU版の `onnxruntime` が再び入るので、その場合は下2行をやり直す。起動ログに「GPU(CUDA)で動かします」「insightface / 高精度」が出ることを確認する。buffalo_lの学習済みモデルは非商用の研究用途に限られる。

### 証明書の準備(評価サーバー側で1回)

`<サーバーIP>` はPi 5から接続するアドレスに置き換える。アドレスが変わった場合は作り直す。

```bash
openssl req -x509 -newkey rsa:2048 -nodes -days 365 -keyout key.pem -out cert.pem \
  -subj "/CN=mirs-stress" -addext "subjectAltName=IP:<サーバーIP>"
```

`cert.pem` だけをPi 5へコピーする。`key.pem` はサーバーに置いたままにし、Gitに追加しない。

### 起動

評価サーバー(PCやJetson)は [MIRS2601_mental-detect](https://github.com/maki235719/MIRS2601_mental-detect) を取得し、このフォルダーの `stress_server_tls.py` から起動する。

```bash
STRESS_CERT=cert.pem STRESS_KEY=key.pem STRESS_TOKEN=<共有トークン> PORT=8000 \
  python stress_server_tls.py <MIRS2601_mental-detectのフォルダー>
```

停止は Jetson の `~/stress/tls/` で `./stop.sh`(このフォルダーの `stop.sh` を同じ場所にコピーして使う)。

Pi 5では上記のROS 2環境を読み込み、同じトークンを設定する。`--drive` を外すと走行せずに判定だけを確認できる。

```bash
export STRESS_TOKEN=<共有トークン>
python3 run.py --observe --stress-url https://<サーバーIP>:8000/ --stress-ca cert.pem  # 判定の確認
python3 run.py --drive --stress-url https://<サーバーIP>:8000/ --stress-ca cert.pem  # 実走行
ros2 topic echo /stress/result
```

SSHのポート転送で暗号化する場合は、通常の `stress_server.py` を使い、`--stress-url http://127.0.0.1:<転送ポート>/` を指定する。それ以外の `http://` は受け付けない。

顔を確認して最初の画像を撮ってから `--stress-seconds`(既定1.8秒)で、時間内に返ったスコアを平均して判定する。2秒以内に判断するための値。3件未満なら判定せず、次の区間を測る。`stress_node.py` は5本の接続(パラメータ `parallel`)を使い回して並行に送り、1秒応答がない送信は打ち切る。ストレス評価時は、カメラ側の顔識別を2スレッドで動かす。

サーバーはこのフォルダーの `stress_server_tls.py` で起動する。接続の使い回しのほか、追い越されて遅れて届いた画像を捨て、初めての人は平常値の学習(60サンプル)を待たずに固定の基準(`FIXED_BASELINE`)で採点する。学習後はその人の平常値を使う。**固定の基準は手で決めた仮の値で、実際の人で検証していない。** しきい値 `--stress-threshold`(既定66)とあわせて実測して決める。2秒の区間ではまばたき率は測れないため、固定の基準では使わない。

ノードだけを起動する場合は `python3 stress_node.py --ros-args -p url:=https://<サーバーIP>:8000/ -p ca_file:=cert.pem`(顔画像の配信にはこのフォルダーの `camera_entry.py` で起動したカメラが必要)。
