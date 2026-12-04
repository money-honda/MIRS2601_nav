# 左右のPWM上限100への変更（2026-10-29）

ユーザーがPWM上限を左右とも100にすることを明示的に依頼。ESP32書き込みのためモーター用バッテリーを外し、USB給電のみとしたことをユーザーが確認した。走行試験や出力を実際に100まで出す試験は依頼範囲に含めず、実施しない。

対象はPiの`/home/mirs2601/mirs260x_migration/firmware/mirs_esp_pio/include/open_loop_control.hpp`。

```cpp
constexpr double OPEN_LOOP_MAX_PWM = 100.0;
```

左右のopen_loop_target()がこの共通上限を使うため、正負両方向で両輪とも絶対値100までになる。現在のエンコーダー不使用モードに適用される。エンコーダーONのPID分岐は別の制御であり、今回変更していない。

変更は上記の定数1か所だけ。換算係数の左300/右290、増加幅2、ゼロ指令・非常停止・通信途絶時の停止、最低PWM未実装の状態は維持。現在のPi設定はユーザーによる変更後の下限0.20/上限0.20、障害物停止OFF、エンコーダー不使用であり、それらも維持する。以前の下限0.10へ勝手に戻さない。

## 保存とビルド

現行ソースと旧書き込み用bin一式をPiの`backups/before-pwm100-20261029.zip`へ保存。巨大なelfは保存せず、復元に必要なfirmware.bin・factory.bin・bootloader.bin・partitions.binとソースを保存した。

実際のmain.cppの制御関数を仮GPIOへ接続してネイティブ実行し、左右の上限+100/-100、実duty100、符号反転時の一旦ゼロ、非常停止・ゼロ指令・不正値での停止、段階的増加を確認した。モーターやGPIOには触れていない。PlatformIOのESP32ビルドに成功。

## 書き込みと確認

書き込み直前にナビの計画を取り消して、ナビ非active・raw指令Publisher0・左右出力ゼロを確認する。ナビと、ESP32用CP2102N USBを使う所有確認済みのmicro_ros_agentだけを止めて書き込む。LiDAR用のCP2102 USBには書き込まない。

地図はエンコーダーを使わない参照方式なので、地図・LiDAR・filter・guardは止めずに維持する。書き込み後はagentとナビを待機状態で起動し、新しいESP診断のmode0・PWM初期化成功・全出力ゼロを確認する。走行指令は出さない。検証結果はverification.json、書き込みログはupload.logを参照。

実施結果：PlatformIOビルド成功、ESP32用USBへ書き込み成功、esptoolのHash of data verifiedを確認。新しいESP診断20件・safe36件で全出力0、mode0、左右のPWM初期化成功、raw指令Publisher0、ナビ非active・設定一致を確認した。LiDAR/filter/map/guardのPIDを維持。速度設定ファイル、encoder設定、navigation_policyのSHAも変更前と一致した。走行試験はしていない。

## 上限を変えた効果

100/255はPWMデューティ約39.2%まで許可する設定。これは実速度・トルク・電力が39.2%になる保証ではない。

換算係数は変えていないため、純直進0.20m/sの指令は従来どおり左60/右58。上限を100にしただけで常に100を出すわけではない。小さい旋回指令も従来の換算値を使う。今回、機体の始動不足が解消したとは確認していない。

変更前控えはbefore/とbefore.zip、変更後ソースはcandidate/。今回の上限変更以外のモーター出力試験、とくに以前辞退された出力45試験は再開しない。
