# TurboWarp - ROS 2 WebSocket Communication Protocol

この資料は、TurboWarp側の実装担当者がROS 2と通信するための仕様書です。

このブリッジは、WebSocketで送られた文字列をROS 2のtopicへ流し、ROS 2のtopicにpublishされた文字列をWebSocketへ返します。WebSocket上ではJSON専用ではなく、任意のUTF-8文字列を扱います。

## 全体構成

```text
TurboWarp
  <-> WebSocket text message
ROS 2 WebSocket Gateway
  <-> std_msgs/String
ROS 2 command/status nodes
```

ROS 2 WebSocket Gatewayは、文字列を中継するだけです。コマンドの解釈やロボットの動作実行は、別のROS 2ノードで行います。

## 接続先

同じPC上でTurboWarpとROS 2を動かす場合:

```text
ws://127.0.0.1:8765
```

TurboWarpを別PCで動かす場合は、ROS 2側を外部接続許可で起動します。

```bash
ros2 launch turbowarp_ros_bridge ws_gateway.launch.py host:=0.0.0.0
```

TurboWarp側はロボットPCのIPアドレスへ接続します。

```text
ws://<robot-pc-ip>:8765
```

例:

```text
ws://192.168.1.50:8765
```

## WebSocketの基本仕様
通信方式:

```text
WebSocket text frame
```

文字コード:

```text
UTF-8
```

バイナリフレーム:

```text
使用しない
```

接続数:

```text
複数クライアント接続可
```

TurboWarpから1つの文字列を送ると、ROS 2 Gatewayは確認応答として次の文字列を返します。

```text
ok
```

この `ok` は「WebSocket Gatewayが受信してROS topicへpublishした」という意味です。ロボットが動作に成功したという意味ではありません。

## Topic対応

TurboWarpからROS 2へ送った文字列は、次のtopicへpublishされます。

```text
/turbowarp/incoming
```

型:

```text
std_msgs/msg/String
```

ROS 2からTurboWarpへ送る場合は、次のtopicへ文字列をpublishします。

```text
/turbowarp/outgoing
```

型:

```text
std_msgs/msg/String
```

`/turbowarp/outgoing` にpublishされた文字列は、接続中のすべてのWebSocketクライアントへ送信されます。

## 最小疎通確認

TurboWarp側から、まずは普通の文字列を送ってください。

```text
hello
```

WebSocketの受信イベントで次の応答が返れば、Gatewayまでは届いています。

```text
ok
```

ROS 2側では次のコマンドで確認できます。

```bash
ros2 topic echo /turbowarp/incoming
```

期待される表示:

```text
data: hello
---
```

ROS 2からTurboWarpへ返す確認:

```bash
ros2 topic pub --once /turbowarp/outgoing std_msgs/msg/String "{data: hello_from_ROS}"
```

TurboWarp側のWebSocket受信イベントで、次の文字列を受け取れれば成功です。

```text
hello_from_ROS
```

## 推奨メッセージ形式

WebSocket Gateway自体は任意文字列を扱いますが、ロボットへの命令はJSON文字列で送ることを推奨します。

TurboWarp側で送る文字列:

```json
{"cmd":"ping"}
```

ROS 2側で返す文字列:

```json
{"ok":true,"cmd":"ping","event":"pong"}
```

JSONを使う理由:

- TurboWarp側で文字列を組み立てやすい
- ROS 2側でパースしやすい
- コマンド名、引数、結果、エラー理由を増やしやすい
- 将来のBehaviorTree風制御をTurboWarp側で作りやすい

## コマンド一覧

### ping

接続確認用コマンドです。

送信:

```json
{"cmd":"ping"}
```

期待される応答:

```json
{"ok":true,"cmd":"ping","event":"pong"}
```

### log

TurboWarpからROS 2側へログ文字列を送ります。デバッグや画面上の動作確認に使います。

送信:

```json
{"cmd":"log","text":"hello from TurboWarp"}
```

期待される応答:

```json
{"ok":true,"cmd":"log","event":"logged","text":"hello from TurboWarp"}
```

### stop

ロボットを停止させるコマンドです。ROS 2側では最終的に `/cmd_vel` へゼロ速度をpublishする想定です。

送信:

```json
{"cmd":"stop"}
```

期待される応答:

```json
{"ok":true,"cmd":"stop","event":"stopped"}
```

### move

指定した速度で一定時間動かすコマンドです。

送信:

```json
{"cmd":"move","linear":0.2,"angular":0.0,"duration":1.0}
```

フィールド:

```text
linear    前後速度[m/s]
angular   回転速度[rad/s]
duration  実行時間[sec]
```

期待される応答:

```json
{"ok":true,"cmd":"move","event":"started"}
```

完了時:

```json
{"ok":true,"cmd":"move","event":"succeeded"}
```

### navigate

Nav2で指定座標へ移動するコマンドです。

送信:

```json
{"cmd":"navigate","x":1.0,"y":0.5,"yaw":0.0}
```

フィールド:

```text
x    map座標系のx[m]
y    map座標系のy[m]
yaw  向き[rad]
```

期待される応答:

```json
{"ok":true,"cmd":"navigate","event":"started"}
```

完了時:

```json
{"ok":true,"cmd":"navigate","event":"succeeded"}
```

失敗時:

```json
{"ok":false,"cmd":"navigate","event":"failed","reason":"aborted"}
```

### cancel

実行中の `move` や `navigate` をキャンセルします。

送信:

```json
{"cmd":"cancel"}
```

期待される応答:

```json
{"ok":true,"cmd":"cancel","event":"canceled"}
```

### status

ROS 2側の現在状態を問い合わせます。

送信:

```json
{"cmd":"status"}
```

期待される応答:

```json
{"ok":true,"cmd":"status","state":"idle"}
```

状態例:

```text
idle
moving
navigating
canceled
error
```

## TurboWarp側の実装方針

TurboWarp側では、WebSocket接続、送信、受信を共通部品として作ってください。

最低限必要な処理:

```text
1. WebSocket URLを指定して接続する
2. 接続状態を保存する
3. 任意文字列をsendする
4. WebSocketのmessageイベントで受信文字列を保存する
5. 必要なら受信文字列をJSONとしてパースする
```

TurboWarp側で作るとよい変数:

```text
ros_url
ros_connected
ros_last_message
ros_last_ok
ros_last_cmd
ros_last_event
ros_last_reason
```

TurboWarp側のブロック例:

```text
ROSに接続 [URL]
ROSへ文字列 [TEXT] を送る
ROSへpingを送る
ROSログ [TEXT] を送る
停止する
速度 [LINEAR] 回転 [ANGULAR] 秒数 [DURATION] で動く
座標 x [X] y [Y] yaw [YAW] へ移動
キャンセルする
状態を問い合わせる
最後のROSメッセージ
最後のROSイベント
```

## TurboWarp側の送信例

接続確認:

```text
{"cmd":"ping"}
```

ログ:

```text
{"cmd":"log","text":"start navigation"}
```

前進:

```text
{"cmd":"move","linear":0.2,"angular":0.0,"duration":1.0}
```

左回転:

```text
{"cmd":"move","linear":0.0,"angular":0.5,"duration":1.0}
```

停止:

```text
{"cmd":"stop"}
```

Nav2移動:

```text
{"cmd":"navigate","x":1.0,"y":0.5,"yaw":0.0}
```

## シーケンス制御の考え方

順序実行、条件分岐、リトライ、BehaviorTree風の構造はTurboWarp側で作ります。

ROS 2側へ送るのは、単発コマンドだけです。

例:

```text
1. {"cmd":"log","text":"start"}
2. {"cmd":"navigate","x":1.0,"y":0.0,"yaw":0.0}
3. ROSから succeeded が返るまで待つ
4. {"cmd":"move","linear":0.0,"angular":0.5,"duration":1.0}
5. {"cmd":"stop"}
```

`run_tree` のようなツリー全体をROS 2へ送るコマンドは、現時点では使いません。

## エラー応答

ROS 2側でコマンドを解釈できない場合は、次のようなJSON文字列を返す想定です。

不正なJSON:

```json
{"ok":false,"cmd":"unknown","event":"error","reason":"invalid_json"}
```

未知のコマンド:

```json
{"ok":false,"cmd":"dance","event":"error","reason":"unknown_command"}
```

引数不足:

```json
{"ok":false,"cmd":"move","event":"error","reason":"missing_field","field":"duration"}
```

実行失敗:

```json
{"ok":false,"cmd":"navigate","event":"failed","reason":"timeout"}
```

## 注意点

- WebSocket Gatewayからの `ok` は受信確認だけです。
- ロボット動作の成功/失敗は、ROS 2側が `/turbowarp/outgoing` へ送るJSONで判断してください。
- WebSocketが切断された場合、TurboWarp側は再接続できるようにしてください。
- 別PCから接続する場合は、ROS 2側を `host:=0.0.0.0` で起動してください。
- WebSocket上では文字列だけを送ってください。バイナリは使いません。
