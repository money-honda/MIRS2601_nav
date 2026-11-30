import math,time
from robot_geometry import GEOMETRY


def scan_points(ranges,angle_min,angle_increment,range_min,range_max,pose):
    return [(pose['x']+d*math.cos(pose['a']+angle_min+i*angle_increment),
             pose['y']+d*math.sin(pose['a']+angle_min+i*angle_increment))
            for i,d in enumerate(ranges) if math.isfinite(d) and range_min<=d<=range_max]


def scan_healthy(ranges,angle_min,angle_increment,range_min,range_max,pose):
    """Require finite observations in every quadrant; NaN/inf is not free space."""
    try:
        metadata=(angle_min,angle_increment,range_min,range_max,pose['x'],pose['y'],pose['a'])
        if (not all(math.isfinite(v) for v in metadata) or not angle_increment
                or not 0<range_min<range_max or len(ranges)<12
                or abs(angle_increment)*len(ranges)>2*math.pi+.1
                or abs(angle_increment)*len(ranges)<2*math.pi-2*abs(angle_increment)):return False
    except (KeyError,TypeError,ValueError):return False
    counts=[0]*4;valid=[0]*4;missing=[]
    for i,d in enumerate(ranges):
        a=(pose['a']+angle_min+i*angle_increment)%(2*math.pi)
        sector=int((a+math.pi/4)%(2*math.pi)/(math.pi/2))
        counts[sector]+=1
        good=math.isfinite(d) and range_min<=d<=range_max
        missing.append(not good)
        if good:valid[sector]+=1
    # A blind wedge straddling two quadrants must not evade the ratio check.
    longest=run=0
    for absent in missing+missing:
        run=run+1 if absent else 0;longest=max(longest,run)
    return (longest*abs(angle_increment)<math.pi/4 and
            all(n>=3 and v>=3 and v/n>=.5 for n,v in zip(counts,valid)))


def front_clear(ranges,angle_min,angle_increment,range_min,range_max,pose,geometry=GEOMETRY,health_ranges=None):
    """Legacy API name; the completed cylinder checks all 360 degrees.

    Radial hits retain the historical front_obstacle reason so existing
    readiness checks accept the profile. It now covers every direction.
    The third result remains an x coordinate for nearest_front_x_m consumers.
    For a cylinder it is the x coordinate of the closest radial obstacle,
    which may lie beside or behind the robot.
    """
    # Alternate health ranges must already be verified against this exact scan
    # by LiveScan. They are never used as obstacle or free-space observations.
    health_ranges=ranges if health_ranges is None else health_ranges
    if len(health_ranges)!=len(ranges):return False,'insufficient_scan',None
    if geometry.shape == 'cylinder':
        if not scan_healthy(health_ranges,angle_min,angle_increment,range_min,range_max,pose):
            return False,'insufficient_scan',None
        closest=None
        for x,y in scan_points(ranges,angle_min,angle_increment,range_min,range_max,pose):
            if geometry.inside_stop_radius(x,y):
                distance=geometry.radial_distance(x,y)
                if closest is None or distance<closest[0]:closest=(distance,x)
        if closest is not None:return False,'front_obstacle',closest[1]
        return True,'clear',None
    front=valid=0; closest=None
    for i,d in enumerate(ranges):
        a=pose['a']+angle_min+i*angle_increment
        if abs(math.atan2(math.sin(a),math.cos(a)))>math.pi/4: continue
        front+=1
        sample=health_ranges[i]
        if math.isfinite(sample) and range_min<=sample<=range_max:valid+=1
        if not math.isfinite(d) or not range_min<=d<=range_max: continue
        x=pose['x']+d*math.cos(a); y=pose['y']+d*math.sin(a)
        if 0<=x<=geometry.front_limit and abs(y)<=geometry.front_half_width:
            closest=x if closest is None else min(x,closest)
    if front<3 or valid<3 or valid/front<.5: return False,'insufficient_front_scan',closest
    if closest is not None: return False,'front_obstacle',closest
    return True,'clear',None


class StopGate:
    def __init__(self):
        self.latched=False; self.obstacle_wait=False; self.clear_since=None
    def decide(self,clear,scan_fresh,command_fresh,endpoints_ok,moving,scan_valid=True,now=None):
        now=time.monotonic() if now is None else now
        reason=('scan_stale' if not scan_fresh else 'command_endpoints' if not endpoints_ok
                else 'invalid_scan' if not scan_valid else 'command_stale' if not command_fresh
                else 'front_obstacle' if not clear else 'clear')
        if reason!='clear': self.clear_since=None
        if moving and reason not in ('clear','front_obstacle'): self.latched=True
        if self.latched: return False,'latched_stop'
        if reason=='front_obstacle': self.obstacle_wait=True
        if reason=='clear' and self.obstacle_wait:
            if self.clear_since is None: self.clear_since=now
            if now-self.clear_since<.5: return False,'confirming_clear'
            self.obstacle_wait=False; self.clear_since=None
        return reason=='clear',reason
    def reset(self,clear,scan_fresh,stationary,endpoints_ok):
        if clear and scan_fresh and stationary and endpoints_ok:
            self.latched=False; self.obstacle_wait=False; self.clear_since=None; return True
        return False
