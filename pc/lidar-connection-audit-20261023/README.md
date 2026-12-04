# 起動時に点群表示が止まる件（2026-10-23）

ユーザーは「LiDARの接続が定期的に切れる」と報告。停止ボタン押下・モーター用バッテリー取り外し・静止を確認。追加質問では、症状は地図画面の点群が消える/更新停止で、発生は起動し始めた時との回答。

旧SSH47757は前日23:54:09のpower off通知で終了済み。新しくWindows標準SSHで接続（76559）。Piの起動後約25分のkernel記録にLiDAR USB disconnect/resetはなし。LiDAR CP2102は/dev/serial/by-id/...467ff0fae9766644a3df8de4a4e8cc7b...→ttyUSB0。電源制御power/control=on、runtime_status=activeでUSB自動休止状態ではない。vcgencmd get_throttledは/dev/vcioがなく取得不能のため、電源不足の有無をその値から判断しない。OSの時刻補正前の日時がkernelログに混ざっていたため、追加の保存はshort-monotonicで実施。

Pi上のLiDAR3194、filter3213、guard3251、agent3271、nav3392、read-only HTTP3525が稼働。nav cancelled/active=false。Pi8768の点群stampは最新に更新していた。一方PCは8766表示サーバー33096のみ待受、8767/8768 SSH転送はなくnative_map_relayも停止。PCの点群は約7分前でnavigation=offline。この時点の表示停止はLiDAR USB切断ではなくPC中継停止と確認できる。以前（10/22）の実際のUSB抜けと同一原因とは扱わない。

outputs/MIRS.ps1 viewをWindows PowerShellで実行し、既存地図を維持して中継とSSH転送を復旧（対話76528）。read-only exportは既存再利用。地図のリセット・LiDARの再起動・走行指令は実施しない。パスワード保存なし。PCは24回のHTTP確認でエラー0、異なる点群stamp22、最大scan age約1.036秒、最終約0.580秒、nav cancelledに復帰。pc-restored-verification.jsonを保存。

Piでは読み取り専用ROSノードで90秒連続確認。raw901/filtered899スキャン、stampは全て異なり、最大受信間隔はraw0.109秒/filtered0.116秒、最大スキャン時刻経過はraw0.108秒/filtered0.120秒。測定中に点群停止は再現しなかった。logs/lidar-connection-readonly-20261023.json、logs/lidar-connection-system-20261023.jsonをPiに保存、PCにも取得する。

現行コマンドの実装を確認済み：Piのmake upはguard→agent→lidar（filterも）→map→navを起動または再利用する。PCのMIRS.ps1 upはSSHでmake upを実行後にOpen-MIRS2601-LiveMap.ps1へ進む。MIRS.ps1 viewはPi側センサー起動をせずPC表示と転送を起動する。make upだけではPCへの中継は作られない。表示を使う間はそのSSH接続ターミナルを維持する。今回は起動処理やドライバのコード変更を行っていない。
