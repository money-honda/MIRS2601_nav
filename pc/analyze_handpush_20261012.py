import json
import math
import os
import time
from pathlib import Path

root = Path('/home/mirs2601/mirs260x_migration/logs')
summary = json.loads((root/'handpush-resume-20261012-current.json').read_text())
rows = [json.loads(line) for line in Path(summary['trace']).read_text().splitlines() if line.strip()]
encoders = [row for row in rows if row['kind']=='encoder']
diagnostics = [row for row in rows if row['kind']=='diagnostic']
scale = 2*math.pi*0.04/4096
distances = [x*scale for x in summary['delta']]
odom_rows = [row for row in rows if row['kind']=='odom' and row['elapsed_s']>=5]
relative_odom = None
if odom_rows:
    odom_start = odom_rows[0]['data']
    odom_end = summary['odom']
    start_yaw = 2*math.atan2(odom_start['qz'],odom_start['qw'])
    end_yaw = 2*math.atan2(odom_end['qz'],odom_end['qw'])
    dx,dy = odom_end['x']-odom_start['x'], odom_end['y']-odom_start['y']
    relative_odom = {
        'start':odom_start,'end':odom_end,
        'delta_in_start_frame_m':[math.cos(start_yaw)*dx+math.sin(start_yaw)*dy,
                                 -math.sin(start_yaw)*dx+math.cos(start_yaw)*dy],
        'yaw_change_degrees':math.degrees(math.atan2(math.sin(end_yaw-start_yaw),math.cos(end_yaw-start_yaw))),
        'reference':'first recorded odometry at or after the recorder 5-second baseline preparation',
    }
result = {
    'measurement_type':os.environ.get('HANDPUSH_MEASUREMENT_TYPE','translation'),
    'user_reported_forward_distance_m':None if os.environ.get('HANDPUSH_MEASUREMENT_TYPE')=='rotation' else float(os.environ.get('HANDPUSH_DISTANCE_M','0.30')),
    'counts':summary,
    'wheel_distances_m':distances,
    'average_distance_m':sum(distances)/2,
    'left_right_distance_difference_m':distances[1]-distances[0],
    'odom_yaw_degrees':math.degrees(2*math.atan2(summary['odom']['qz'],summary['odom']['qw'])),
    'relative_odometry':relative_odom,
    'max_abs_adjacent_count_difference':[max((abs(b['data'][i]-a['data'][i]) for a,b in zip(encoders,encoders[1:])),default=None) for i in (0,1)],
    'max_abs_motor_command_pwm_duty':{str(i):max((abs(row['data'][i]) for row in diagnostics),default=None) for i in (3,4,6,7,8,9)},
}
if result['measurement_type']=='rotation':
    result['user_reported_left_rotation_degrees']=float(os.environ.get('HANDPUSH_ANGLE_DEGREES','90'))
    result['encoder_inferred_rotation_degrees']=math.degrees((distances[1]-distances[0])/0.397)
    result['note']='Hand rotation can involve crawler slip; encoder angle is an estimate, not an independent physical angle measurement.'
path = root / ('handpush-result-20261012-'+time.strftime('%H%M%S')+'.json')
path.write_text(json.dumps(result,indent=2))
print(json.dumps({'result':result,'saved':str(path)}),flush=True)
Path(summary.get('stop_marker',str(root/'handpush-resume-20261012-stop'))).write_text('completed handpush measurement\n')

