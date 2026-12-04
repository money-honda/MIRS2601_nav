"""Provisional correction for explicit forward-distance requests only.

Edit these variables, then at rest run:
    bash tools/mirs-command.sh reload-motion
Map coordinates, map clicks, raw LiDAR ranges and proximity stops keep their
existing units. Encoder mode automatically disables this provisional ratio.
This straight-motion observation does not calibrate turns or the sensed map.
"""
import hashlib,json,math

DISTANCE_CORRECTION_ENABLED = True
MEASURED_REAL_DISTANCE_M = 1.0725
MEASURED_MAP_DISTANCE_M = 1.104097443981705

# Fixed goal radius in map metres, independent of trip length and distance correction.
ARRIVAL_RADIUS_M = 0.12

def validate(enabled,real_distance,map_distance):
    if type(enabled) is not bool:raise ValueError('DISTANCE_CORRECTION_ENABLED must be True or False')
    if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in (real_distance,map_distance)):
        raise ValueError('Measured real/map distances must be finite and positive')
    if not math.isfinite(map_distance/real_distance) or map_distance/real_distance<=0:
        raise ValueError('Distance ratio must be finite and positive')
    return {'enabled':enabled,'measured_real_distance_m':float(real_distance),'measured_map_distance_m':float(map_distance)}

SETTINGS=validate(DISTANCE_CORRECTION_ENABLED,MEASURED_REAL_DISTANCE_M,MEASURED_MAP_DISTANCE_M)
if type(ARRIVAL_RADIUS_M) not in (int,float) or not math.isfinite(ARRIVAL_RADIUS_M) or ARRIVAL_RADIUS_M<=0:
    raise ValueError('Arrival radius must be finite and positive')
SETTINGS['arrival_radius_m']=float(ARRIVAL_RADIUS_M)

DISTANCE_SETTINGS_ID=hashlib.sha256(json.dumps(SETTINGS,sort_keys=True).encode()).hexdigest()

def map_distance_scale(use_encoders):
    return MEASURED_MAP_DISTANCE_M/MEASURED_REAL_DISTANCE_M if DISTANCE_CORRECTION_ENABLED and not use_encoders else 1.

def forward_goal(pose,distance,maximum,use_encoders):
    if type(distance) not in (int,float) or not math.isfinite(distance) or not 0<distance<=maximum:
        raise ValueError(f'前へ進む距離を0より大きく{maximum:g}m以内で指定してください')
    if not pose or not all(math.isfinite(pose[k]) for k in ('x','y','a')):
        raise ValueError('機体の現在位置と向きを確認できません')
    scale=map_distance_scale(use_encoders);mapped=distance*scale
    return [pose['x']+mapped*math.cos(pose['a']),pose['y']+mapped*math.sin(pose['a'])],scale

def arrival_tolerance_map(distance_m,scale):
    return ARRIVAL_RADIUS_M

def status(use_encoders):
    return dict(SETTINGS,active=DISTANCE_CORRECTION_ENABLED and not use_encoders,
                map_metres_per_real_metre=map_distance_scale(use_encoders),settings_id=DISTANCE_SETTINGS_ID,
                scope='forward_distance_only',provisional=True)
