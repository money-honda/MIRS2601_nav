"""Map-session-bound virtual walls. This module is independent of ROS and HTTP."""
import hashlib, json, math, os, tempfile, threading
from pathlib import Path

MAX_WALLS, MAX_COORD, MAX_LENGTH = 200, 1000.0, 100.0


def map_session(info):
    stamp = info.get('map_load_time') or {}
    sec, ns = stamp.get('sec', 0), stamp.get('nanosec', 0)
    if not isinstance(sec, int) or not isinstance(ns, int) or (sec == 0 and ns == 0):
        raise ValueError('地図の識別時刻がないため仮想壁を編集できません')
    return f'{sec}:{ns}'


def validate(walls):
    if not isinstance(walls, list) or len(walls) > MAX_WALLS:
        raise ValueError('壁線の数が上限を超えています')
    result=[]
    for wall in walls:
        if not isinstance(wall,(list,tuple)) or len(wall)!=2: raise ValueError('壁線は始点と終点で指定してください')
        points=[]
        for p in wall:
            if not isinstance(p,(list,tuple)) or len(p)!=2: raise ValueError('壁線の座標を確認してください')
            if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or abs(v)>MAX_COORD for v in p):
                raise ValueError('壁線の座標範囲を確認してください')
            points.append([float(p[0]),float(p[1])])
        length=math.dist(*points)
        if not .05<=length<=MAX_LENGTH: raise ValueError('壁線の長さは0.05〜100mにしてください')
        result.append(points)
    return result


class WallStore:
    def __init__(self,path): self.path=Path(path); self.lock=threading.RLock()
    def get(self,info):
        session=map_session(info)
        with self.lock:
            try: data=json.loads(self.path.read_text())
            except FileNotFoundError: data={'map_session':session,'walls':[]}
            walls=validate(data.get('walls')) if data.get('map_session')==session else []
            raw=json.dumps(walls,sort_keys=True,separators=(',',':'))
            revision=hashlib.sha256((session+raw).encode()).hexdigest()
            return {'map_session':session,'revision':revision,'walls':walls}
    def replace(self,info,walls):
        session=map_session(info); walls=validate(walls)
        with self.lock:
            self.path.parent.mkdir(parents=True,exist_ok=True)
            fd,name=tempfile.mkstemp(prefix='.virtual-walls-',dir=self.path.parent,text=True)
            try:
                with os.fdopen(fd,'w') as f:
                    json.dump({'map_session':session,'walls':walls},f,allow_nan=False,separators=(',',':'))
                    f.flush();os.fsync(f.fileno())
                os.replace(name,self.path)
            finally:
                if os.path.exists(name): os.unlink(name)
        raw=json.dumps(walls,sort_keys=True,separators=(',',':'))
        revision=hashlib.sha256((session+raw).encode()).hexdigest()
        return {'map_session':session,'revision':revision,'walls':walls}


def rasterize(walls,origin,resolution,width,height):
    if not walls:return set()
    walls=validate(walls)
    if not math.isfinite(resolution) or resolution<=0 or len(origin)!=2 or not all(math.isfinite(v) for v in origin):
        raise ValueError('地図の原点または解像度を確認してください')
    blocked=set()
    for (ax,ay),(bx,by) in walls:
        n=max(1,math.ceil(math.dist((ax,ay),(bx,by))/(resolution*.4)))
        for i in range(n+1):
            t=i/n;x=math.floor((ax+(bx-ax)*t-origin[0])/resolution);y=math.floor((ay+(by-ay)*t-origin[1])/resolution)
            if 0<=x<width and 0<=y<height: blocked.add((x,y))
    return blocked
