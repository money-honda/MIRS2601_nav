from pathlib import Path

# Apply targeted text and diagram changes directly to the user's current
# OOXML package, using the previously verified run-preserving editor.
template_path=Path(__file__).resolve().parent.parent/'range_update_20261031'/'update_ranges.py'
code=template_path.read_text(encoding='utf-8')
replacements=[
 ('対象は正面約1.0mで静止し、周囲の空間と停止手段を確保する。',
  '対象は基準取得用に正面約1.50mで静止し、周囲の空間と停止手段を確保する。'),
 ('四隅の20mm角支柱は中心から4cmの範囲を除外する。',
  '四隅の20mm角支柱は、各中心から半径4cm以内の円形範囲（境界を含む）の測定点を除外する。'),
 ('対象が正面約1.0mで静止した状態で、人物と距離の基準を取得する。',
  '対象が正面約1.50mで静止した状態で、人物と距離の基準を取得する。'),
 ('LiDAR基準で対象の反射面まで約1.25m。',
  'LiDAR中心から対象の反射面まで約1.0m。1.0m以下で停止し、多少の前後差を許容して追い直さない。'),
 ('0.50rad/s',
  '1.0rad/s（実速度は未校正）'),
 ('約1.50mから接近し、実測1.25±0.10mでの停止を3回連続で達成する。衝突・後退は0件。',
  '約1.50mから接近し、約1.0mで停止する動作を3回連続で確認する。多少の前後差は許容し、衝突・後退・停止後の再接近は0件。'),
 ('以下はMVPの評価目標案であり、達成済みの数値ではない。障害物停止ONで条件を揃え、初回の実機試験は最大3秒とする。距離・指令・停止理由・左右出力と目視結果を記録する。',
  '以下はMVPの評価目標案であり、達成済みの数値ではない。初回は最大3秒の駆動・停止確認とする。到達評価は安全確認後、旋回・観測待ちを含む時間上限を設定し、障害物停止ONで実施する。距離・指令・停止理由・左右出力と目視結果を記録する。'),
 ('人物認識と静止測距、分離環境での制御試験は確認済みで、実機の接近・停止は未確認。カメラとLiDARの校正、顔向きの基準、左右駆動のばらつきを調整し、測距と停止位置の再現性を評価する。',
  '人物認識と静止測距、分離環境での制御試験は確認済み。支柱除外半径4cm・人物停止1.0m・旋回指令1rad/sの更新は実機への反映待ちで、接近・停止も未確認。校正と左右駆動のばらつきを調整し、測距・停止位置の再現性を評価する。'),
]
start=code.index('replacements=[')
end=code.index('\n]\n',start)+len('\n]')
code=code[:start]+'replacements='+repr(replacements)+code[end:]
code=code.replace("OUTPUT=ROOT/'自律移動について_修正版.docx'","OUTPUT=ROOT/'自律移動について_整合修正版.docx'")
exec(compile(code,str(template_path),'exec'),globals())
