# 支柱ごとに12cm四方を除外（2026-10-19 夜）

ユーザーの明示依頼に基づき、左右の2cm角柱それぞれにmask_size_m=0.12を設定。物理寸法と除外寸法を別フィールドにし、辺長は正確に120mm（余白の追加なし）。中心は左(0.250,0.140)、右(0.250,-0.152)m。範囲は左X[.19,.31],Y[.08,.20]、右X[.19,.31],Y[-.212,-.092]m。
12cm枠内の別物体も含めて除外されることをユーザーへ説明済み。枠は物理前端の外にも及ぶ。物理支柱の位置検証を維持し、明示枠の上限は12cm、支柱原点との重なり禁止。枠を空きと扱わず、除外点はNaNで柱の陰を未観測のままにする。

同日の記録51組のraw/filtered点群で再生試験。旧枠では14回body_obstacle、新枠では0回。12cmの正確な辺長、上限、前後の別物体、範囲外反射の保持など16試験がローカルとPiで通過。
Piへself_filter_model.pyとself_filter_config.jsonのみ反映し、filter/guard/navを再起動。地図とSLAMは維持。live_scan_safety.pyは既存版から変更していない。途中で試作した20度の支柱死角判定は不採用・未反映。
反映後、モーター電源を外したまま実データ30スキャンを確認し、30/30で前進判定可、エラー0、guardのscan_reason/motion_reasonはclear、cmd_vel発行元0。実際の走行は行っていない。目的地移動はidleに戻っているため再度選ぶ必要がある。
Piバックアップ updates/before-post-mask12-20261019.zip、更新updates/navigation-post-mask12-20261019-v1.zip、検証logs/post-mask12-live-verification-20261019.json。
Pi最終PID filter4034、guard4051、nav4068。LiDAR launcher3827（補助電源接続後の再起動で復旧）。SSH session67153。WSLの認証済みControlMaster /tmp/mirs2601-codex-20261013も利用可。

先にLiDARのUSB断を20:40:39のカーネルログで確認。ttyUSB0→ttyUSB2へ再認識され古いdriverが止まった。driver再起動だけでは回転せず、ユーザーが補助電源を挿し直してから再びdriverを起動し、3秒raw28/filtered20で復旧。USB断が本人の操作かは未回答。自動再発進はせず移動要求を取り消した。
