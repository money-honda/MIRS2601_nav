from pathlib import Path
import shutil,json,hashlib

HERE=Path(__file__).resolve().parent
BEFORE=HERE/'before'; CANDIDATE=HERE/'candidate'
shutil.copytree(BEFORE,CANDIDATE,dirs_exist_ok=True)

def write(name,text):
    p=CANDIDATE/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text,encoding='utf-8')

def edit(name,old,new):
    p=CANDIDATE/name;s=p.read_text(encoding='utf-8')
    assert s.count(old)==1,(name,old,s.count(old))
    write(name,s.replace(old,new,1))

write('tools/robot_shape_settings.json',json.dumps({'robot_radius_m':.375,'human_clearance_m':.625},indent=2)+'\n')
write('tools/robot_shape_settings.py','''"""Shared circular body and human standoff settings. No ROS or motion actions."""
from dataclasses import dataclass,asdict
from pathlib import Path
import json,math,hashlib

SETTINGS_PATH=Path(__file__).with_suffix('.json')

@dataclass(frozen=True)
class ShapeSettings:
    robot_radius_m: float
    human_clearance_m: float

    def __post_init__(self):
        for value in (self.robot_radius_m,self.human_clearance_m):
            if type(value) not in (int,float) or not math.isfinite(value):
                raise ValueError('半径と対人距離は有限の数値で指定してください')
        if not .1<=self.robot_radius_m<=1.5:
            raise ValueError('robot_radius_m は0.1〜1.5mで指定してください')
        if not .1<=self.human_clearance_m<=3.:
            raise ValueError('human_clearance_m は0.1〜3.0mで指定してください')
        if not .65<=self.stop_center_distance_m<=4.5:
            raise ValueError('半径と対人距離の合計は0.65〜4.5mにしてください（追跡可能範囲）')

    @property
    def stop_center_distance_m(self):return self.robot_radius_m+self.human_clearance_m

    def clearance(self,center_distance_m):return center_distance_m-self.robot_radius_m

    @property
    def settings_id(self):
        return hashlib.sha256(json.dumps(asdict(self),sort_keys=True).encode()).hexdigest()

    def status(self):
        return dict(asdict(self),stop_center_distance_m=self.stop_center_distance_m,
                    distance_reference='base_link_center_to_tracked_lidar_surface',settings_id=self.settings_id)

def load_settings(path=SETTINGS_PATH):
    data=json.loads(Path(path).read_text(encoding='utf-8'))
    if type(data) is not dict or set(data)!={'robot_radius_m','human_clearance_m'}:
        raise ValueError('設定項目はrobot_radius_mとhuman_clearance_mの2つです')
    return ShapeSettings(**data)

SETTINGS=load_settings()

def settings_current(settings=SETTINGS):
    try:return load_settings()==settings
    except (OSError,ValueError,TypeError):return False

if __name__=='__main__':
    print(json.dumps(SETTINGS.status(),ensure_ascii=False,indent=2))
    print('単位はm。半径はbase_link中心からの外縁、対人距離は外縁から追跡中の人のLiDAR反射まで。')
    print('停止中に編集し、reload-motionで機体寸法を再読込後、人物接近テストを新しく起動してください。')
''')
edit('tools/robot_geometry.py','from dataclasses import dataclass','from dataclasses import dataclass,asdict\nimport hashlib,json\nfrom robot_shape_settings import SETTINGS as SHAPE_SETTINGS,load_settings')
edit('tools/robot_geometry.py','GEOMETRY = RobotGeometry()', '''GEOMETRY = RobotGeometry(width=2*SHAPE_SETTINGS.robot_radius_m,length=2*SHAPE_SETTINGS.robot_radius_m,
                         cylinder_radius=SHAPE_SETTINGS.robot_radius_m)
GEOMETRY_SETTINGS_ID=hashlib.sha256(json.dumps(asdict(GEOMETRY),sort_keys=True).encode()).hexdigest()

def geometry_settings_current():
    try:return load_settings().robot_radius_m==GEOMETRY.cylinder_radius
    except (OSError,ValueError,TypeError):return False

def require_geometry_match(status):
    if not geometry_settings_current():
        raise ValueError('機体寸法が変更されています。停止後にreload-motionで再読込してください')
    if (status or {}).get('geometry_settings_id')!=GEOMETRY_SETTINGS_ID:
        raise ValueError('機体寸法が停止処理と一致しません。reload-motionで再読込してください')
''')
edit('tools/robot_geometry.py','"""The completed robot has a 750 mm disc centred on base_link.','"""Circular body centred on base_link; radius comes from robot_shape_settings.json.')
edit('tools/front_obstacle_stop.py','from robot_geometry import motion_clear,GEOMETRY','from robot_geometry import motion_clear,GEOMETRY,GEOMETRY_SETTINGS_ID,geometry_settings_current')
edit('tools/front_obstacle_stop.py',"        allowed,reason=self.gate.decide(","        allowed,reason=self.gate.decide(") if False else None
edit('tools/front_obstacle_stop.py',"        allowed,reason=self.gate.decide(motion_ok,self.fresh(),now-self.command_at<.3,self.endpoints(),self.moving(),", "        if not geometry_settings_current():\n            v=w=0.;motion_ok=False;motion_reason='geometry_settings_reload_required'\n        allowed,reason=self.gate.decide(motion_ok,self.fresh(),now-self.command_at<.3,self.endpoints(),self.moving(),")
edit('tools/front_obstacle_stop.py',"'geometry':GEOMETRY.shape,'policy_version'", "'geometry':GEOMETRY.shape,'robot_radius_m':GEOMETRY.cylinder_radius,'geometry_settings_id':GEOMETRY_SETTINGS_ID,'geometry_settings_current':geometry_settings_current(),'policy_version'")
edit('tools/pin_navigation.py','from robot_geometry import GEOMETRY','from robot_geometry import GEOMETRY,GEOMETRY_SETTINGS_ID,require_geometry_match')
edit('tools/pin_navigation.py',"        if self.guard.get('policy_version')!=POLICY_VERSION:","        require_geometry_match(self.guard)\n        if self.guard.get('policy_version')!=POLICY_VERSION:")
edit('tools/pin_navigation.py',"            self.snapshot.update(policy_version=POLICY_VERSION,", "            self.snapshot.update(geometry_settings_id=GEOMETRY_SETTINGS_ID,robot_radius_m=GEOMETRY.cylinder_radius,\n                                 policy_version=POLICY_VERSION,")
edit('tools/pin_navigation.py',"            self.snapshot.update(geometry_settings_id=GEOMETRY_SETTINGS_ID,robot_radius_m=GEOMETRY.cylinder_radius,", "            self.snapshot.update(geometry_settings_id=GEOMETRY_SETTINGS_ID,robot_radius_m=GEOMETRY.cylinder_radius,\n                                 geometry_settings_match=bool(self.guard and self.guard.get('geometry_settings_id')==GEOMETRY_SETTINGS_ID),")
edit('tools/camera_approach/camera_lidar_navigation.py','from live_scan_safety import LiveScan','from live_scan_safety import LiveScan\nfrom robot_geometry import require_geometry_match')
edit('tools/camera_approach/camera_lidar_navigation.py',"        if g.get('policy_version')!=POLICY_VERSION", "        require_geometry_match(g)\n        if g.get('policy_version')!=POLICY_VERSION")
edit('tools/camera_approach/camera_lidar_navigation.py',"('until 1 m' if self.settings.max_duration_s is None", "(f'until {self.settings.stop_distance_m:g} m' if self.settings.max_duration_s is None")
edit('tools/reload_motion.py','    from distance_settings import DISTANCE_SETTINGS_ID','    from distance_settings import DISTANCE_SETTINGS_ID\n    from robot_geometry import GEOMETRY_SETTINGS_ID')
edit('tools/reload_motion.py',"            if state.get('motion_settings_id')==MOTION_SETTINGS_ID", "            if (state.get('geometry_settings_id')==GEOMETRY_SETTINGS_ID and state.get('geometry_settings_match')) and state.get('motion_settings_id')==MOTION_SETTINGS_ID")

write('updates/gaze-approach-test-20261113/shape_approach_settings.py','''"""Distance bounds for the 5 m standalone test, leaving legacy settings unchanged."""
from dataclasses import asdict
import math
from local_approach_settings import ApproachSettings

class ShapeApproachSettings(ApproachSettings):
    def __post_init__(self):
        # Reuse all original speed, timeout, pulse and alignment validation.
        values=asdict(self);values.update(stop_distance_m=1.,reference_distance_m=1.5)
        ApproachSettings(**values)
        if any(type(v) not in (int,float) or not math.isfinite(v)
               for v in (self.stop_distance_m,self.reference_distance_m)):
            raise ValueError('Invalid body-relative standoff')
        if not .65<=self.stop_distance_m<self.reference_distance_m<=5.5:
            raise ValueError('Body-relative standoff exceeds the test tracking range')
''')
edit('updates/gaze-approach-test-20261113/controller.py','from gaze_surface_track import SurfaceTrack,ReflectionPending','from gaze_surface_track import SurfaceTrack,ReflectionPending\nfrom robot_shape_settings import SETTINGS as SHAPE_SETTINGS,settings_current\nfrom shape_approach_settings import ShapeApproachSettings')
edit('updates/gaze-approach-test-20261113/controller.py',"ROOT=Path('/home/mirs2601/mirs260x_migration')",'ROOT=Path(__file__).resolve().parents[2]')
edit('updates/gaze-approach-test-20261113/controller.py','    def control_one_look(self):','''    def sensors_ready(self):
        super().sensors_ready()
        if not settings_current():
            raise ValueError('機体半径・対人距離が変更されました。テストを停止して起動し直してください')

    def control_one_look(self):''')
edit('updates/gaze-approach-test-20261113/controller.py',"base.ApproachSettings(linear_mps=.1,angular_rps=.4,max_duration_s=None,stop_distance_m=1.)", "ShapeApproachSettings(linear_mps=.1,angular_rps=.4,max_duration_s=None,\n        stop_distance_m=SHAPE_SETTINGS.stop_center_distance_m,\n        reference_distance_m=max(1.5,SHAPE_SETTINGS.stop_center_distance_m+.1))")
edit('updates/gaze-approach-test-20261113/controller.py',"    node=GazeApproach(","    node=GazeApproach(") if False else None
edit('updates/gaze-approach-test-20261113/run_test.py','from live_view_recovery import require_idle','from live_view_recovery import require_idle\nfrom robot_shape_settings import SETTINGS as SHAPE_SETTINGS,settings_current')
edit('updates/gaze-approach-test-20261113/run_test.py',"'obstacle_stop':args.obstacle_stop,'events':[]}","'obstacle_stop':args.obstacle_stop,'shape_settings':SHAPE_SETTINGS.status(),'events':[]}")
edit('updates/gaze-approach-test-20261113/run_test.py',"    def guard_ready():\n        return", "    def guard_ready():\n        if not settings_current():raise RuntimeError('半径・対人距離が変更されました。テストを起動し直してください')\n        return")
edit('updates/gaze-approach-test-20261113/run_test.py',"        print('周囲の障害物停止: '+args.obstacle_stop.upper()+' / 点群異常・対象喪失・残り1mでの停止は有効',flush=True)","        print(f'機体半径 {SHAPE_SETTINGS.robot_radius_m:g}m / 外縁から人まで {SHAPE_SETTINGS.human_clearance_m:g}m / 中心からの停止距離 {SHAPE_SETTINGS.stop_center_distance_m:g}m',flush=True)\n        print('周囲の障害物停止: '+args.obstacle_stop.upper()+' / 点群異常・対象喪失・設定距離での停止は有効',flush=True)")
# The selected surface tracker uses base_link points, not the laser origin.
edit('updates/gaze-approach-test-20261113/run_test.py',"        report['before_start']=status", "        if not math.isclose(status.get('stop_distance_m',-1),SHAPE_SETTINGS.stop_center_distance_m,rel_tol=0.,abs_tol=1e-9):\n            raise RuntimeError('対人停止距離が制御処理と一致しません')\n        report['before_start']=status\n        report['before_start']['human_clearance_m']=SHAPE_SETTINGS.clearance(status['distance_m'])")

files=[]
for p in CANDIDATE.rglob('*'):
    if not p.is_file() or p.suffix not in ('.py','.json'):continue
    rel=p.relative_to(CANDIDATE);before=BEFORE/rel
    if not before.exists() or before.read_bytes()!=p.read_bytes():
        files.append({'path':rel.as_posix(),'before_sha256':hashlib.sha256(before.read_bytes()).hexdigest() if before.exists() else None,'after_sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
(HERE/'manifest.json').write_text(json.dumps(files,indent=2),encoding='utf-8')
print('changed_files',len(files))
for f in files:print(f['path'])
