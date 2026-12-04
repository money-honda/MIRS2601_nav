# 反映済み：残角一括補正・半径12cm・直進最低PWM40


- 2026-11-02 18:59:57 自律移動担当: 追加3点を反映完了。残角90度未満は100%を一回で補正（最大3秒・補正後3度超なら反復せず停止）、到着半径は全距離・距離倍率共通で地図上12cm、直進最低PWMは左右40/255。直進指令0.10m/s・停止0・旋回35/60・上限100は維持。ESP32書き込みをユーザーの電源取り外し確認後に実施し、内容一致・左右ゼロ・非走行を確認。編集はturn_settings/staged_turn/distance_settingsとESP32のmain/open_loop_controlのみ。共有ナビ/プランナー・仮想壁・UIは保持。実機走行未試験。記録: updates/single-turn-arrival-20261102/deployment.json と final-verification.json。今回の編集作業は完了。


詳細はmanifest.json、deployment.json、final-verification.jsonと試験ログを参照。
