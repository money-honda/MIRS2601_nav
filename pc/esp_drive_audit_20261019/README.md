# ESP32の左右駆動処理の確認（2026-10-19）

ユーザーは配線に異常を見つけられず、再度動かした際には右側だけが動いたと報告。ESPで両方のクローラーを動かすコードになっているか確認する依頼。今回、走行指令・ファーム書換えは行っていない。

Piから現在の firmware/mirs_esp_pio/src/main.cpp、include/hardware_config.hpp、platformio.ini を読み取りコピー。ソースSHA256は drive_logic_result.json に記録。ソースの確認はESP内のフラッシュ全体の読み出し照合ではない。

直進時 angular_z=0 では l_vel_cmd=linear_x、r_vel_cmd=linear_x。旋回時は右=linear_x+.397/2*angular_z、左=linear_x-.397/2*angular_z。左右のエンコーダー速度をそれぞれのPIDへ戻し、両方のPWMを毎回出力。左PWM26/DIR27、右PWM32/DIR33で4ピンは重複なし。左右のPWM初期化はそれぞれledcAttach(20kHz,8bit)。RCは無効。停止ラッチ時とゼロ速度指令時は両方をゼロへ戻す。

audit_drive.py は実際の update_rc_command、pid_control を抽出してC++でコンパイルする。GPIO出力と測定速度は模擬に置換。直進、後退、左右逆向きのその場旋回、前進時の角度補正、左右独立の速度フィードバック、停止ラッチ、ゼロ指令の7ケースが通過。テストで物理ピン電圧・モーター回転・実際のArduinoドライバ動作までは保証しない。

先の実走行ログ post-gap12-authorized-trial2-20261019.json でも、直進開始時は左右とも約0.1m/sを指令。左PWM約35〜37・右約40〜64、その後右PWM計算値は255へ到達。両PWM初期化成功フラグは1。従って「右に指令を出していない」とする説明は記録と合わない。ただし、今回右だけ動いたというユーザー操作そのものの記録はまだ取得していない。動いた側が変わったため、原因を右ハードのみに断定しない。旋回指令・低速時の摩擦・速度フィードバック・電源/ドライバ等の切り分けが残る。

今回の状態取得時ナビは planned、activefalse、requested_linear_mps=0。追加の非ゼロ速度指令は発行していない。ユーザーへ「今回の右だけの動作は地図の目的地移動か、前進のみのコマンドか、別ESPテストか」を質問した。

## 地図操作と電源の追加確認
ユーザーの「次は右のみ」は、地図で目的地を選択して移動開始した際の現象との回答。今回はその動作そのものの時系列ログを取得していない。取得した現在のplanned目的地[-.114807,.795424]、姿勢[-.012544,-.083343,a1.420507]は、目的地方位約1.687radに対し角度誤差約.266rad。既存followの閾値.25radより大きいため、同じ条件で開始すれば最初は並進ゼロ・左旋回になる。現在のplanned状態を、前回の実走行開始時刻の証拠と混同しない。追加の走行はしていない。

ユーザーがUSB3からUSB2への変更・電流不足を質問。Piは現在再起動後約17分。起動時以外にUSB切断、低電圧、過電流を示すkernel記録は見つからず。ただしvcgencmd get_throttledは/dev/vcioがなく取得不可。デバイスツリー chosen/power/max_current の4バイトは0,0,11,184=3000mA。usb_max_current_enable=0、usb_over_current_detected=0。これは起動時の認識/検出値であり、駆動中の電圧測定ではない。
lsusb -t: CP2102とCP2102Nはどちらも12Mbps、カメラ480Mbps。USB2でも通信速度の仕様を満たす。Raspberry Pi公式資料では5V3AのPi5はUSB全体600mA、5V5A時1.6A（ファンも予算共有）。USB3ポートに移すだけで全体の上限が増えるわけではない。カメラなど同時負荷を含むUSB電源の余裕不足は可能性として残る。モーター駆動電源は別バッテリーなので、USB電源不足とモーター駆動側の電圧低下は分けて調べる。モーター電源を外した状態で元ポートへ戻す比較、駆動時電圧の測定などが次の切り分け。電流上限を強制拡張する設定は変更しない。
参照: https://www.raspberrypi.com/documentation/hardware/raspberrypi/power.html 、https://pip-assets.raspberrypi.com/categories/685-app-notes-guides-whitepapers/documents/RP-009856-WP-1-USB%20Power%20delivery%20on%20Raspberry%20Pi%205.pdf 、Silicon Labs CP2102/CP2102N公式仕様。Piソース/ESPファーム/USB設定は今回未変更。
