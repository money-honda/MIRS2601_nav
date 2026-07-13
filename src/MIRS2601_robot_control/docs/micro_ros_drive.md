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

## ROS 2トピック

- Subscribe: `/cmd_vel` (`geometry_msgs/msg/Twist`)
- Subscribe: `/motor_pwm` (`geometry_msgs/msg/Vector3`, x=left PWM, y=right PWM)
- Publish: `/odom` (`nav_msgs/msg/Odometry`)
- Publish: `/tf` (`tf2_msgs/msg/TFMessage`, `odom` -> `base_link`)
- Publish: `/wheel_ticks` (`geometry_msgs/msg/Vector3Stamped`, x=left ticks, y=right ticks)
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
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
ros2 topic echo --once /odom
ros2 topic echo --once /wheel_ticks
ros2 topic echo --once /encoder_raw
ros2 run tf2_ros tf2_echo odom base_link
```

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
