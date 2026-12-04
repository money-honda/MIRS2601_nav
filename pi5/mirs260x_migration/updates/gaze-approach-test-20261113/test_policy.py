"""Body test only: obstacle switch never bypasses sensor-health checks."""
import math

def guard_problem(guard,obstacle_stop=True):
    if not guard:return '停止処理の新しい状態を待っています'
    if guard.get('latched',True):return '異常停止が保持されています'
    age=guard.get('scan_age_s')
    if type(age) not in (int,float) or not math.isfinite(age) or not -.1<=age<=.35:
        return 'LiDARの点群が古い、または届いていません'
    if guard.get('scan_health_source')!='verified_raw':return '元の点群の検証待ち'
    reason=guard.get('scan_reason')
    if reason not in ('clear','front_obstacle'):return 'LiDARの全周データを確認できません: '+str(reason)
    if obstacle_stop and reason=='front_obstacle':return '全周360度・半径50cm以内に反射があります（障害物停止ON）'
    return None
