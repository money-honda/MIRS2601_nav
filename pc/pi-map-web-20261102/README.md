# Pi 5の地図・走行画面を、別のPCから開く

2026-11-02、Piへ配置・起動・直接接続確認済み。
**Pi 5自身で画面を配信します。今まで使っていたPCの起動や中継は必要ありません。**

## ブラウザで開くURL

- Piと同じWi-Fi／LAN内：`http://172.25.16.157:8769/`
- 同じTailscaleネットワークに接続したPC：`http://100.110.57.46:8769/`

画面で接続コードを入力します。コードはPiで次を実行すると確認できます。

```bash
cd /home/mirs2601/mirs260x_migration
make web-info
```

他PCにHTML・Python・ROSをインストールする必要はありません。
TailscaleのURLを使う場合は、そのPCもPiへ到達できるTailscaleの接続が必要です。
LANのIPアドレスはWi-Fiやネットワークが変わると変わる場合があります。`make web-info` で現在のURLを確認してください。

## Piの起動後

地図のWebサービスはPi起動時に自動で立ち上がります。SSHを閉じても停止しません。
ただし、LiDAR・ESP32通信・地図作成の処理が停止している場合は、従来どおりPiで次を実行します。

```bash
cd /home/mirs2601/mirs260x_migration
make up
```

ブラウザでは地図、点群、現在位置を確認でき、目的地・前進距離の設定、経路確認、移動開始、停止を使えます。
画面を開くだけで走行を開始しません。実際の走行前には機体の周囲と停止操作を確認してください。
移動を開始するPCは一度に1台とし、操作を別のPCへ移すときは一度停止します。
既存の接続確認と停止処理、障害物停止のON/OFF設定などを引き継ぎます。

## Webサービスの操作

すべてPi上の `/home/mirs2601/mirs260x_migration` で実行します。

```bash
make web          # 配信を開始し、URLと接続コードを表示
make web-info     # URLと接続コードを表示
make web-status   # 配信の稼働状況
make web-stop     # 配信を停止
```

`make web-stop` はWeb配信だけを停止します。走行を終えるときは先に画面の「停止」で機体を停止してください。
配信だけを再起動する場合：

```bash
systemctl --user restart mirs-map-web.service
```

コードはPi内の `/home/mirs2601/mirs260x_migration/logs/map-web-access-code` に権限600で保存されます。
起動ごとには変わりません。ブラウザの認証は8時間、またはWebサービス再起動までです。
認証が切れた場合は同じコードで接続し直してください。

## 構成

Piの配信プログラムは `/home/mirs2601/mirs260x_migration/tools/map_web/`。

- `pi_map_web.py`：Pi内の地図データをメモリーに受信し、LAN・TailscaleのIPにWebサービスを展開。ネットワーク変更も約5秒ごとに確認。
- `loopback_map.py`：既存の走行API `127.0.0.1:8767` へ必要な操作を中継。Webサーバー内部の8766はPi内専用。
- `share_live_map.py`：外部向け8769の認証と操作元確認。Host、接続元のネットワーク、操作時のOrigin、既存の操作トークンを確認。
- `live-map.html` / `map_view.js`：地図と操作画面。相対URLで通信するため、どのPCで開いてもそのPiに接続。
- ユーザーサービス：`/home/mirs2601/.config/systemd/user/mirs-map-web.service`。

Pi内の既存API8767／8768、ROS、フォルダー全体や任意URLは公開しません。
インターネットへのポート公開はしていません。LAN内はHTTP、Tailscale経由は既存VPNの経路で接続します。
Wi-Fiの端末間通信制限やTailscale側のアクセス制限がある場合は、そのネットワーク設定の確認が必要です。

## 確認結果

- PCとPiの両方で10試験成功。認証、Host/Origin/操作トークン確認、必要なファイルだけの公開、地図の直接取得、古い観測の保持を検証。
- 走行APIのpreview/start/heartbeat/stopの転送は、模擬APIで確認。実機への走行指令は送信していません。
- PCからPiのTailscale URLへ、SSHポート転送なしで直接ログイン。地図23,560セル、異なる2時刻のスキャン更新、約0.5秒の点群鮮度を確認。
- 既存のLiDAR、ESP32通信、ガード、位置予測、SLAM、ナビゲーション、地図出力のPIDは前後で一致。走行コードのハッシュも維持。
- 配信サービスactive/enabled、ユーザーLinger=yes。自動起動を設定済み。Pi本体の再起動を伴う試験と、別PCからの実機走行は未実施。

配置前バックアップ：`/home/mirs2601/mirs260x_migration/backups/before-pi-map-web-20261102-151720.zip`。
配置記録：`/home/mirs2601/mirs260x_migration/logs/map-web-install-20261102.json`。
PCからの接続記録：このフォルダーの `pc-direct-verification.json`。認証コードとcookieは記録していません。

今回追加したのはWeb配信とMakefileのWeb操作だけです。走行・旋回・LiDARの設定は変更していません。
PC中継で共有する最初の案は取りやめ、PC共有用の追加コマンドと起動ファイルも取り消しました。
