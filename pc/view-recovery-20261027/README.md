# 点群が戻らない起動・表示コマンドの修正（2026-10-27）

## 問題

ユーザーは、接続切れのたびに`make up`と`MIRS.ps1 view`を実行しても点群が表示されないと報告。従来はLiDARプロセスの存在、PC/Pi HTTPの200応答だけで再利用を決めていた。USB再認識後に削除済みttyUSBを開いたままのドライバーや、古い点群を返す表示サーバーを正常扱いするため、同じ手順では復旧しない不備があった。

## 変更

### Pi

実機から取得済みの最新`mirs_command.py`（SHA `01833971e812ad31bc530ca6f0acf29955daf134cd68dd0c0d2c826bd3a8f479`）を現在のPiと再照合して基準にした。古い平置きコピーは使っていない。

- `start('lidar')`は既存プロセスがあっても、現在のUSB接続と実際に開いているFDを調べる。削除済み・接続先変更・シリアル未オープンなら、所有するドライバーだけを終了して起動し直す。
- 新しい`recover-view`はraw/filteredの時刻が実際に進み、新鮮な有効点が届くことを確認する。rawが止まっていればLiDARを1回、rawは正常でfilteredだけ止まっていればfilterを1回復旧する。
- 点群と地図への投影が新鮮で、時刻が変わることまで確認する。ROS点群は正常でread-only exporterだけが止まっていれば、そのexporterだけを再起動する。
- LiDAR/filterの再起動前はナビ非active・raw指令Publisher0・safe出力20サンプル以上0を確認。走行中、停止を確認できない、USB未認識、対象処理の所有が確認できない場合は操作せず理由を出す。
- PIDの再利用・別プロジェクトや別ポートの処理・重複したexporterを無差別に終了しない。生の`/cmd_vel`は購読しない。速度Publisherや走行指令、地図リセット操作は作らない。

`bash tools/mirs-command.sh recover-view`で呼べる。`make up`にも削除済みUSB FDの検出が適用される。USBが物理的に未接続のときや、地図・TF自体が正常でないときまで成功扱いはしない。

Pi変更ファイルは`tools/mirs_command.py`と新規`tools/live_view_recovery.py`だけ。ナビ・guard・柱/ケーブル除外・幾何情報・速度・後退禁止・DDSは変更していない。

### PC

普段の`outputs/MIRS.ps1 view`が呼ぶ`Open-MIRS2601-LiveMap.ps1`を更新し、`LiveMapHealth.ps1`を追加した。

- 接続200だけでは成功としない。地図・スキャン・投影があり、取得経過3秒未満、スキャン時刻が進むことを確認する。
- Piの配信は正常でPC中継だけ古い場合、そのプロジェクトのrelayだけを再起動する。
- SSH転送は応答するが点群が止まった場合、現在の転送を維持したままPiで`recover-view`を実行する。
- 転送が切れた・応答しない場合は、その転送のポート所有者がこのプロジェクトの既知SSHか確認してから再接続する。別処理のポートは自動解放しない。
- 新しい転送の開始コマンドにも`recover-view`を組み込み、単にexporterを起動するだけの処理から変更した。
- PowerShell 5.1で日本語を含むスクリプトを読めるようUTF-8 BOMで保存。既存の`MIRS.ps1`の呼び出し方は変わらない。

ローカルの古い平置き`outputs/mirs_command.py`も、反映した最新Piソースに同期。変更前PCファイルは`before/`に保存した。

## 検証・反映

- PC/PiのPython模擬試験19件通過。削除済みFD・接続先変更・USB未接続・PID所有の不一致・ナビactive・指令Publisher・非ゼロ/未受信の停止出力・raw停止・filterだけ停止・exporterだけ停止・重複・古いHTTPペイロード等を確認。
- Windows PowerShell 5.1の21チェック通過。点群欠損・古い/未来時刻・PC/Pi時計差・固定スキャン時刻・別SSH処理拒否・PS構文を確認。
- 修正後の本物の`MIRS.ps1 view`を実行し、Pi側の復旧確認から表示用SSH転送の維持まで確認。
- 実機ではナビ非active・停止出力0を確認後、所有するLiDAR取得プロセスだけを一度終了。`recover-view`で再起動され、点群と地図投影が復帰した。map8130/filter5686/guard5669/nav5703/agent4495は維持。LiDARだけ12933→13546。
- 復旧後、PC側8回で8種類の点群時刻、エラー0、最終点群経過約0.32秒・投影434点を確認。nav active=false。将来のネットワーク安定性を保証するものではない。

Piバックアップ：`backups/before-view-recovery-20261027-175758.zip`。
Pi記録：`logs/view-recovery-install-20261027.json`、`logs/view-recovery-integration-20261027.json`、`logs/view-recovery-YYYYMMDD-HHMMSS.json`。
控えは`pi-verification.tar.gz`、PC側最終確認は`pc-final-stream.json`。

今回、実USBを抜き差しする試験はしていない。削除済みFDは既存事故の実記録と模擬試験で、ドライバー停止からの復帰は実機で検証した。自動復旧を常駐させたものではなく、ユーザーが`view`/`up`を実行した際の復旧である。

## ユーザー操作

Piを起動済みであれば、PCのoutputsフォルダーで次を実行する。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\MIRS.ps1 view
```

Piの通常起動からまとめる場合は`MIRS.ps1 up`。パスワード要求には通常どおり入力し、表示用SSH接続が始まったターミナルは表示中開いたままにする。USB未接続と表示された場合は、LiDARのUSB・補助電源を接続して同じコマンドを再実行する。
