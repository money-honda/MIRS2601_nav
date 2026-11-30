"""Shared circular body and human standoff settings. No ROS or motion actions."""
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
