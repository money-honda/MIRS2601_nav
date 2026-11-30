# 速度上限の変更（2026-10-29）

ユーザーが、完成した機体が重くモーター出力が足りないとして速度上限の変更と変更方法の説明を依頼。指定値はなかったため、現行のエンコーダー不使用ファームのPWM上限60/255に合わせ、速度指令上限を0.10から0.20m/sへ変更した。

変更対象はPiの`/home/mirs2601/mirs260x_migration/tools/motion_settings.py`のMAX_LINEAR_SPEEDのみ。MIN_LINEAR_SPEED=0.10、OBSTACLE_STOP_ENABLED=False、エンコーダー不使用、後退禁止は維持する。ESP32ファームとPWM上限60/255を変更せず、走行試験も行わない。

## 今後の変更手順

PiへSSH接続したターミナルで編集する。

```bash
cd /home/mirs2601/mirs260x_migration
nano tools/motion_settings.py
```

該当部分は以下。

```python
MIN_LINEAR_SPEED = 0.10
MAX_LINEAR_SPEED = 0.20
```

単位はm/sの指令値。0 < MIN_LINEAR_SPEED <= MAX_LINEAR_SPEEDとする。nanoではCtrl+O、Enterで保存、Ctrl+Xで終了し、機体を停止させた状態で次を実行する。

```bash
bash tools/mirs-command.sh reload-motion
```

このコマンドは設定値・現在の停止出力・ナビ非activeを確認してguard/navだけ再起動する。PCの表示接続や地図、LiDAR、ESP32通信はそのまま使う。Pi再起動後も設定ファイルの値が使われる。

## 出力との関係と制限

エンコーダー不使用のため実速度を測定・補正しておらず、0.20m/sで実際に走る保証ではない。直進指令が0.20まで上がった場合、ソース計算上は左PWM60、右58（255段階）となる。従来の0.10では30/29だった。

現行のファームに別のPWM上限60があるため、速度上限をさらに上げても、モーター出力はそこで頭打ちになる。その値はfirmware/mirs_esp_pio/include/open_loop_control.hppのOPEN_LOOP_MAX_PWMで、変更にはESP32への再ビルド・書き込みが必要。

速度上限を上げても、目的地まで30cm以下の場合や向き合わせ・旋回等は既存の低速処理を使う。MIN_LINEAR_SPEEDは0.10のままなので、以前の15cm直進試験をそのまま再実施しても上限0.20の効果は確認できない。純旋回の0.25rad/sと、そのときの実duty約14も今回の変更では変わらない。今回、始動出力不足自体が解決したとは判断しない。

変更前のファイルはPiのbackups/before-speed-limit-20261029.zipとupdates/speed-limit-20261029/before.zipへ保存済み。今回の変更は設定のみで、以前辞退された出力45の追加試験を再開するものではない。

反映前後にfreshな診断・safe指令、rawPublisher0、左右要求/PWM/duty0を確認し、reload-motion成功後にナビの上限0.20/下限0.10と設定一致を確認した。実際のpolicyの上限クランプ・0指令停止・後退拒否も読み取り専用の評価で確認。走行試験・ESP32書き込みはしていない。
