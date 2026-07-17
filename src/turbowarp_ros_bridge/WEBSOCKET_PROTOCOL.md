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

TurboWarpから1つの文字列を送っても、ROS 2 Gateway単体は確認応答を返しません。

返答は、`/turbowarp/incoming` を処理したROS 2コマンドノードが `/turbowarp/outgoing` にpublishしたJSON文字列だけです。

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

WebSocketの受信イベントで次の応答が返れば、Gatewayとコマンドノードまで届いています。

```json
{"ok":false,"cmd":"unknown","event":"error","reason":"invalid_json"}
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

TurboWarp側の `move: x ,y ,r` ブロックから送る速度指令です。

送信:

```json
{"cmd":"move","x":50,"y":0,"r":0}
```

フィールド:

```text
x  前後方向の指令値[%]。正で前進、負で後退
y  左右方向の指令値[%]。現在の差動二輪ROS側では受信のみで未使用
r  回転方向の指令値[%]。正で左回転、負で右回転
```

ROS 2側のデフォルト変換:

```text
linear.x  = x * 0.003  [m/s]
angular.z = r * 0.01   [rad/s]
duration  = 0.2        [sec]
```

`duration` は省略可能です。TurboWarp側で同じ `move` を繰り返し送る前提なので、省略時は短い保持時間になります。

送信:

```json
{"cmd":"move","x":50,"y":0,"r":0,"duration":0.5}
```

低レベル互換形式として、ROS速度を直接指定する形式も受け付けます。

```json
{"cmd":"move","linear":0.2,"angular":0.0,"duration":1.0}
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
{"ok":true,"cmd":"status","event":"status","state":"idle","active_cmd":"","datas":["state","idle","active_cmd","","move_linear",0.0,"move_angular",0.0,"move_x",0.0,"move_y",0.0,"move_r",0.0,"x_to_linear_scale",0.003,"r_to_angular_scale",0.01]}
```

状態例:

```text
idle
moving
navigating
canceled
error
```

`datas` はTurboWarp側でリスト展開しやすいように、次のようなキー・値の交互リストです。

```text
["state","idle","active_cmd","","move_linear",0.0,...]
```

TurboWarp側で `datas` をリストに展開すると、`state` や `move_linear` などの値を取り出せます。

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
move: x [X] ,y [Y] ,r [R]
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
{"cmd":"move","x":50,"y":0,"r":0}
```

左回転:

```text
{"cmd":"move","x":0,"y":0,"r":50}
```

停止方向の速度指令:

```text
{"cmd":"move","x":0,"y":0,"r":0}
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
4. {"cmd":"move","x":0,"y":0,"r":50}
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
{"ok":false,"cmd":"move","event":"error","reason":"missing_field","field":"x"}
```

実行失敗:

```json
{"ok":false,"cmd":"navigate","event":"failed","reason":"timeout"}
```

## 注意点

- WebSocket Gatewayは自動応答を返しません。
- ロボット動作の成功/失敗は、ROS 2側が `/turbowarp/outgoing` へ送るJSONで判断してください。
- WebSocketが切断された場合、TurboWarp側は再接続できるようにしてください。
- 別PCから接続する場合は、ROS 2側を `host:=0.0.0.0` で起動してください。
- WebSocket上では文字列だけを送ってください。バイナリは使いません。
