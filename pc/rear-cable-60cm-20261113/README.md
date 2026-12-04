# 後方ケーブル除外を20〜60cmへ変更（2026-11-13）

ユーザー指定によりPiへ反映済み。

- LiDAR基準で後方20〜60cm、左右各25cm（幅50cm）の長方形。
- tools/self_filter_config.jsonのrear_end_mを0.45から0.60へ変更。
- tools/self_filter_model.pyの登録範囲上限も0.60へ変更。
- 支柱の除外半径、他の除外範囲、全周50cmの停止判定、後退禁止は維持。
- 実レンジフィルターで境界・範囲外保持など12項目成功。
- 停止状態でfilter/guard/navを再読込し、新モデルのSHAと点群の更新を確認。
- 最終出力ゼロ・速度指令元ゼロ。実機走行、地図リセット、ファーム変更なし。

再読込時に作業ロックとCLIのロックが競合したため、元設定で処理を復旧後、親側のロックを保持したまま新しいPythonプロセスからstart関数を呼ぶ方法で再実施し成功。

Pi上の確認記録：updates/rear-cable-60cm-20261113/verification.json

変更前バックアップ：backups/rear-cable-before-60cm-20261113-173941.zip
