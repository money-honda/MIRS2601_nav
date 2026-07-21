# micro-ROS実機駆動

Arduinoに `arduino/mirs_diff_drive_micro_ros/mirs_diff_drive_micro_ros.ino` を書き込み、
PC側ではmicro-ROS Agentを起動して実機の駆動系をROS 2に接続する。

## ピン割り当て

| ESP32 GPIO | 接続 |
| --- | --- |
| 33 | 左MD PWM |
| 32 | 左MD DIR |
| 26 | 右MD PWM |
| 27 | 右MD DIR |
| 18 | 左Encoder A |
| 19 | 左Encoder B |
| 16 | 右Encoder A |
| 17 | 右Encoder B |

同一機体で動作実績のある `6kam/mirs260x-esp` に合わせ、エンコーダはA相の
`CHANGE`だけでカウントする。現在のA/B配線では、AとBが同値のとき左は加算、
右は減算する。車体前進を正とするため、モーター正転時のDIRは左右ともHIGHとする。
エンコーダ配線は変更せず、左右のtickをソフト上で符号補正する。PWM周波数は5 kHzとする。
速度PIDは過去実装の線速度ゲインを現在の角速度・時間ベースの式へ単位変換し、
左Kp=4.0、右Kp=3.2、Ki=12、Kd=0.032を初期値とする。
車輪間隔は90度旋回時のオドメトリ85.2度、実測83度から0.390 mへ補正している。

## ROS 2トピック

- Subscribe: `/cmd_vel` (`geometry_msgs/msg/Twist`)
- Subscribe: `/motor_pwm` (`geometry_msgs/msg/Vector3`, x=left PWM, y=right PWM)
- Publish: `/odom` (`nav_msgs/msg/Odometry`)
- Publish: `/tf` (`tf2_msgs/msg/TFMessage`, `odom` -> `base_link`)
- Publish: `/wheel_ticks` (`geometry_msgs/msg/Vector3Stamped`, x=left ticks, y=right ticks)
- Publish: `/wheel_velocity` (`geometry_msgs/msg/Vector3Stamped`, x/y=左右車輪速度[m/s])
- Publish: `/motor_output` (`geometry_msgs/msg/Vector3`, x/y=適用PWM, z=0:停止/1:cmd_vel/2:raw PWM)
- Publish: `/encoder_raw` (`geometry_msgs/msg/Vector3Stamped`, x=left AB state, y=right AB state)

Nav2を実機で動かすときは、Nav2の出力先を `/cmd_vel`、オドメトリ入力を `/odom` にする。

## 起動

```bash
source install/setup.bash
ros2 launch MIRS2601_robot_control real_drive_micro_ros.launch.py
```

ESP32 Dev Moduleは通常 `/dev/ttyUSB0` として見えるため、launchのデフォルトも
`/dev/ttyUSB0` にしている。別ポートで見えた場合だけ `serial_device:=...` を指定する。

別端末で速度指令を送って、車輪の向きとエンコーダの符号を確認する。

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}"
ros2 topic echo --once /odom
ros2 topic echo --once /wheel_ticks
ros2 topic echo --once /encoder_raw
ros2 run tf2_ros tf2_echo odom base_link
```

`/cmd_vel` は1000 msでタイムアウトするため、動作試験では1回だけではなく連続送信する。
停止するときは `ros2 topic pub` を `Ctrl+C` で終了する。

## 開ループ診断

PID制御やオドメトリを介さず、micro-ROS接続中のモーター出力とエンコーダ入力だけを
確認するときは、次の診断用スケッチを使用する。

```text
arduino/micro_ros_drive_diagnostic/micro_ros_drive_diagnostic.ino
```

診断用スケッチのトピックは次のとおり。

- Subscribe: `/motor_pwm` (`geometry_msgs/msg/Vector3`, x=left PWM, y=right PWM)
- Publish: `/wheel_ticks` (`geometry_msgs/msg/Vector3Stamped`)
- Publish: `/wheel_cps` (`geometry_msgs/msg/Vector3Stamped`)
- Publish: `/motor_output` (`geometry_msgs/msg/Vector3`, x/y=applied PWM, z=watchdog state)

PWM指令が500 ms以上途切れた場合は左右とも停止する。診断用スケッチも過去実装と
同じA相のみのカウント、左右別のエンコーダ方向、左右別のDIR極性、5 kHz PWMを使う。

ESP32向けコンパイル例:

```bash
tools/bin/arduino-cli --config-file tools/arduino-cli.yaml compile \
  --fqbn esp32:esp32:esp32 \
  --build-path tools/arduino-build/micro_ros_drive_diagnostic \
  src/MIRS2601_robot_control/arduino/micro_ros_drive_diagnostic
```

診断用スケッチを書き込んでmicro-ROS Agentを起動した後、左右を順番に一定PWMで
駆動するテストは次のコマンドで実行する。最初の試験では車体を固定して駆動輪を
床から浮かせておく。

```bash
source install/setup.bash
ros2 run MIRS2601_robot_control drive_open_loop_test.py \
  --pwm 120 --duration 1.5 \
  --phases left-forward right-forward
```

逆転も含める場合は `left-reverse right-reverse` を `--phases` に追加する。
ここでの `forward` は過去実装で前進に使われていたDIR極性への正PWMを表す。
現在の配線でも実際に前進することを目視確認する。出力される `command_seen` が
`True`で、駆動した側の `delta_ticks` と `peak_abs_cps` が十分に変化することを確認する。

## 実機調整が必要な値

sketch冒頭の以下を実機に合わせて調整する。

- `WHEEL_RADIUS_M`
- `WHEEL_SEPARATION_M`
- `ENCODER_TICKS_PER_REV`
- `MAX_WHEEL_SPEED_RAD_S`
- `KP`, `KI`, `KD`

車輪が前進指令で逆回転する場合は、該当モータのDIR出力またはエンコーダの符号を反転する。
左右旋回が逆になる場合は、左右のモータまたはエンコーダの対応を確認する。

## Arduino CLI

このワークスペースではArduino CLIを `tools/bin/arduino-cli` に配置し、
設定とボードパッケージも `tools/` 以下に置いている。

Arduino Due Native USB Port向けのコンパイル例:

```bash
tools/bin/arduino-cli --config-file tools/arduino-cli.yaml compile \
  --fqbn arduino:sam:arduino_due_x \
  --build-path tools/arduino-build/mirs_diff_drive_due \
  src/MIRS2601_robot_control/arduino/mirs_diff_drive_micro_ros
```

書き込み例:

```bash
tools/bin/arduino-cli --config-file tools/arduino-cli.yaml upload \
  --fqbn arduino:sam:arduino_due_x \
  --port /dev/ttyACM0 \
  src/MIRS2601_robot_control/arduino/mirs_diff_drive_micro_ros
```

micro_ros_arduinoはAVR Uno/Nano系を対象外としている。
実機はESP32、Due、SAMD、Teensyなどの対応ボードを使う必要がある。

ESP32 Dev Module向けのコンパイル例:

```bash
tools/bin/arduino-cli --config-file tools/arduino-cli.yaml compile \
  --fqbn esp32:esp32:esp32 \
  --build-path tools/arduino-build/mirs_diff_drive_esp32 \
  src/MIRS2601_robot_control/arduino/mirs_diff_drive_micro_ros
```

ESP32 Dev Moduleへの書き込み例:

```bash
tools/bin/arduino-cli --config-file tools/arduino-cli.yaml upload \
  --fqbn esp32:esp32:esp32 \
  --port /dev/ttyUSB0 \
  src/MIRS2601_robot_control/arduino/mirs_diff_drive_micro_ros
```
