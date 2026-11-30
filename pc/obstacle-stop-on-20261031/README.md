# LiDARの障害物停止をON（2026-10-31）

Piの `/home/mirs2601/mirs260x_migration/tools/motion_settings.py` の `OBSTACLE_STOP_ENABLED` を `False` から `True` へ変更し、停止出力ゼロを確認してから停止処理と目的地移動処理へ再読込した。変更後、双方の設定IDの一致とONを確認した。走行指令は出していない。

停止範囲はLiDAR中心から半径50cm、全周。4本の柱と、後方20～45cm・幅50cmの既存ケーブル除外は保持。速度・角速度、後退禁止、エンコーダーOFF、形状・除外設定は変更していない。共通スイッチのため、地図の経路計画の障害物回避もONとなる。

停止処理の40回の報告はすべてONで、スキャンは新鮮、左右出力はゼロ、走行指令の配信元も0。異常停止の保持は変更前後ともなし。現在、除外範囲外の後方50cm以内に反応があり、`scan_reason:front_obstacle`、`motion_reason:near_obstacle` となっている。物体がケーブルかどうかは確認していない。除外範囲を勝手に拡大していない。

設定バックアップ：`/home/mirs2601/mirs260x_migration/backups/motion-settings-before-obstacle-on-20261031-051527-307677.py`

検証結果：このフォルダーの `verification.zip` と `verification/`。実機走行による停止距離の試験は未実施。

新しい設定ID：`780db4f8433e32883273670c12a44fcff78123b0e3e58890531aed309b9c9e91`
