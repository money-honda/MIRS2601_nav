# 地図画面の復旧（2026-10-22）

ユーザーが地図を開けないと報告。Piではmap/nav/agent/guard/LiDAR/filterプロセスは稼働していたが、PCの8766表示サーバーとSSH転送は停止していた。既存Open-MIRS2601-LiveMap.ps1はWSLのview-map.sh呼出しで応答待ち。WSLのサービスや他作業を一括停止せず、Windows標準SSHとPythonで表示できる経路を追加した。

Pi新規 tools/live_map_http.py は /map_dynamic、/scan、TFの読み取り専用ROSノード。map→laser/base_linkの変換はスキャンと同時刻のTFのみ使用し、到着待ち1秒を超えた点群は表示へ投影しない。速度Publisherや移動サービスは作らない。HTTPは127.0.0.1:8768/stateのみ、JSON・gzip対応。起動用 tools/start_native_map_http.py は既存の同一サービスを再利用し、別サービスのポートを奪わない。

Windows native_map_relay.pyはSSH転送8768へアクセスして既存live-map-state.jsonの形式で保存。PiとPCの時計差を補正し、地図や点群の元の経過時間を保持。古いデータの繰返し取得を最新扱いしない。既存serve_live_map_windows.pyのWSL再接続はMIRS_DISABLE_WSL_RECOVERY=1の環境下のみ抑止する分岐を追加した。HTML/地図フレーム/運転処理は変更していない。

SSHはWindows標準の対話接続35344（-N、127.0.0.1:8767→Pi8767および8768→Pi8768）を起動。パスワードは保存していない。PC表示サーバーPID33096、中継PID13388。Piの読み取り専用ノードPID4098。確認時点の値であり、次回再利用前には起動名を確認する。

Open-MIRS2601-LiveMap.ps1とMIRS.ps1をWSL経由からWindows標準SSHへ変更。既存サーバー・転送が正常ならそのまま画面を開く。新規起動ではPC補助処理をHiddenで開始、ブラウザを開いてから同じターミナルでSSH認証する。地図を使う間は認証したSSHターミナルを開いたままにする。Windows PowerShell 5.1でも日本語を正しく読み込めるUTF-8 BOMで保存。変更前の2本はこのフォルダに退避済み。

画面接続復旧後、Pi側では /scan_raw、/scan、/map、/map_dynamic の各Publisherは存在するが5秒の受信は全て0だった。ユーザーはLiDAR回転中・5V補助電源接続済みと回答。cmdlineとUSBシリアルを確認したsllidar_node PID3223だけを終了し、既存helperでLiDAR受信を再起動（launcher4675、logs/lidar-make-20261022-212041-747134.log）。filter3242は継続、地図/SLAMはリセットしていない。

最終HTTP確認はverification.json。HTTP200、地図285×151、地図の経過約0.55秒、投影済み点群438点・経過約0.46秒、method=tf_at_scan_timestamp、navigation=cancelled/activefalse。実際の走行指令は一切送っていない。左右モーターの方向変更後の実機前進試験はまだ未実施。

ユーザー向けURLは http://127.0.0.1:8766/ 。PC側outputsで .\MIRS.ps1 view、またはPowerShell -ExecutionPolicy Bypass -File フルパス\MIRS.ps1 view。初回にPiのパスワードを求められたら入力し、接続ターミナルを開いたままにする。Piのセンサー起動は従来のmake up等を使用する。

## 点群が再度消えた際の復旧と原因確認（同日追記）
ユーザーが「LiDARは回転しているが点群が表示されない」と報告。PCの最後の点群は約259秒前、8767/8768の転送はconnection refused、既存SSHセッション89961/35344はConnection resetで終了していた。Pi自体は再起動しておらずuptime約36分。
Pi kernelで21:25:57にLiDAR CP2102のUSB切断、-19のIOエラー、21:25:58にttyUSB2→ttyUSB0への再認識を確認。点群最終時刻もその切断直前と一致。HTTPのmap/TF受信は継続していたが、scan受信と投影済み点群は約208秒古かった。従って見た目だけの問題ではなくLiDAR USB切断に伴う受信停止と、PC側SSH中継切断が重なっていた。
新しいWindows標準SSHでPiへ再接続（対話47757）、8767/8768の転送を53770で復旧。対象cmdline/USBを確認し、nav activefalseの状態で古いsllidar_node PID4961を終了。helperからLiDAR受信を再起動（launcher5313、logs/lidar-make-20261022-213000-173763.log）。filter3242、map/SLAM、HTTP4098を継続。地図のリセットや走行指令はなし。
最終確認pointcloud-recovery-verification.json：20秒の確認、36/36サンプルが新鮮で、点群stampも36種類、最大経過0.673秒、最後415点・経過0.569秒。nav cancelled/activefalse、raw指令publisher0。
ユーザーは切断直前の操作確認に「差し込みが甘かった」と回答。今回の切断原因としてコネクタの差し込み不足が報告された。電源容量不足とは断定しない。しっかり挿し、ケーブルを引っ張らないよう保持する必要がある。現在は点群受信・表示用中継とも復旧。
