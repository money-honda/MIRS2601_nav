"""Unknown map cells may be planned through; missing laser data may not.

All checks operate on the latest scan transformed at its own timestamp.
No dependencies on ROS, no interpretation of NaN/inf as empty space.
"""
import math
import numpy as np
from front_obstacle_logic import scan_points,scan_healthy
from robot_geometry import GEOMETRY,motion_clear
from self_filter_model import active_model


def guard_map_free(info, values, pose, x, y, geometry=GEOMETRY):
    """Require the fresh map's complete free patch for a bounded scan gap."""
    if (info.resolution <= 0 or abs(info.origin.orientation.z) > 1e-6
            or abs(info.origin.orientation.w-1) > 1e-6):
        return False
    c, s = math.cos(pose['a']), math.sin(pose['a'])
    ix = math.floor((pose['x'] + c*x - s*y - info.origin.position.x) / info.resolution)
    iy = math.floor((pose['y'] + s*x + c*y - info.origin.position.y) / info.resolution)
    n = max(1, math.ceil(geometry.turn_radius / info.resolution))
    if ix < n or iy < n or ix+n >= info.width or iy+n >= info.height:
        return False
    return bool((values[iy-n:iy+n+1, ix-n:ix+n+1] == 0).all())


def swept_protection_known_free(info, values, pose, linear, geometry=GEOMETRY):
    # Cover all headings for the next 0.8 s, including the stop radius and cell extent.
    if (geometry.shape != 'cylinder' or not math.isfinite(linear) or linear <= 0
            or not .01 <= info.resolution <= .2
            or abs(info.origin.orientation.z)>1e-6 or abs(info.origin.orientation.w-1)>1e-6):
        return False
    r=info.resolution
    x=(pose['x']-info.origin.position.x)/r
    y=(pose['y']-info.origin.position.y)/r
    radius=(geometry.turn_radius+linear*.8)/r+1/math.sqrt(2)
    x0,y0=math.floor(x-radius),math.floor(y-radius)
    x1,y1=math.ceil(x+radius),math.ceil(y+radius)
    if x0<0 or y0<0 or x1>=info.width or y1>=info.height:
        return False
    rows,columns=np.ogrid[y0:y1+1,x0:x1+1]
    mask=(columns+.5-x)**2+(rows+.5-y)**2<=radius**2
    return bool((values[y0:y1+1,x0:x1+1][mask]==0).all())


class LiveScan:
    def __init__(self,ranges,angle_min,increment,range_min,range_max,laser_in_body,geometry=GEOMETRY,source_ranges=None):
        self.ranges=ranges;self.amin=angle_min;self.inc=increment
        self.minimum=range_min;self.maximum=range_max;self.laser=laser_in_body;self.geometry=geometry
        args=(ranges,angle_min,increment,range_min,range_max,laser_in_body)
        self.points=scan_points(*args);self.filtered_healthy=scan_healthy(*args)
        self.healthy=self.filtered_healthy;self.health_ranges=ranges
        self.health_source='filtered';self.masked_return_count=0
        self.self_model=active_model()
        if source_ranges is not None:
            if self.self_model is None:
                raise ValueError('元データの照合に必要な機体の除外設定がありません')
            if not self.self_model.matches_pose(laser_in_body):
                raise ValueError('LiDARの位置と機体の除外設定が一致しません')
            expected,indices,_=self.self_model.filter(source_ranges,angle_min,increment,range_min,range_max)
            if (len(expected)!=len(ranges) or
                    any(not ((math.isnan(a) and math.isnan(b)) or a==b) for a,b in zip(expected,ranges))):
                raise ValueError('LiDARの元データと機体の除外処理後の点群が一致しません')
            # Acquisition health uses only the exact verified source frame.
            # All obstacle points and visibility checks continue using ranges.
            self.health_ranges=tuple(source_ranges);self.health_source='verified_raw'
            self.masked_return_count=len(indices)
            self.healthy=scan_healthy(self.health_ranges,angle_min,increment,range_min,range_max,laser_in_body)
        if self.self_model is not None and not self.self_model.matches_pose(laser_in_body):
            self.healthy=False

    def world_points(self,pose):
        c,s=math.cos(pose['a']),math.sin(pose['a'])
        return [(pose['x']+c*x-s*y,pose['y']+s*x+c*y) for x,y in self.points]

    def observed(self,x,y,margin=.04):
        """Finite evidence, tolerating bounded holes between two valid rays.

        A small hole may cover at most 12 degrees and 7 cm at this sample's
        depth. Both boundaries must see beyond the sample. Do not extrapolate
        past the scan field, accept a broad blind wedge, or change raw hits.
        """
        p=self.laser;dx=x-p['x'];dy=y-p['y'];d=math.hypot(dx,dy)
        if d<self.minimum:return False
        a=math.atan2(dy,dx)-p['a']
        if not self.inc or len(self.ranges)<3:return False
        # Unwrap relative to the actual scan interval (LiDAR can face backwards).
        centre=self.amin+(len(self.ranges)-1)*self.inc/2
        a=centre+math.atan2(math.sin(a-centre),math.cos(a-centre))
        index=round((a-self.amin)/self.inc)
        full=abs(self.inc)*len(self.ranges)>=2*math.pi-abs(self.inc)*2
        def value_at(i):
            if full:i%=len(self.ranges)
            if not 0<=i<len(self.ranges):return None
            value=self.ranges[i]
            return value if math.isfinite(value) and self.minimum<=value<=self.maximum else None
        centre_value=value_at(index)
        if centre_value is not None:
            # A missing adjacent ray no longer vetoes a valid measurement.
            nearby=[v for i in (index-1,index,index+1) if (v:=value_at(i)) is not None]
            return min(nearby)>=d+margin
        # A removed post return is unobserved. Ordinary neighbouring-ray
        # interpolation cannot turn its shadow into free space. A genuine
        # finite ray past a post edge above remains usable.
        if self.self_model is not None and self.self_model.shadowed(x,y):return False
        if not full and not 0<=index<len(self.ranges):return False
        limit=max(1,math.ceil(math.radians(12)/abs(self.inc)))
        boundaries=[]
        for direction in (-1,1):
            for step in range(1,limit+1):
                value=value_at(index+direction*step)
                if value is not None:
                    boundaries.append((step,value));break
            else:return False
        span=sum(v[0] for v in boundaries)*abs(self.inc)
        return span<=math.radians(12) and d*span<=.07 and min(v[1] for v in boundaries)>=d+margin

    def bounded_gap(self,x,y,min_boundary_range=0.):
        """Bounded holes for map support; never evidence of free space alone.

        Ordinary holes retain the 12 degree limit. A registered post's wider
        mask may use up to 22 degrees only when that same post explains the
        complete missing interval and both boundaries see past the sample.
        Callers still require independent, fresh, explicitly free map cells.
        """
        p=self.laser;a=math.atan2(y-p['y'],x-p['x'])-p['a']
        centre=self.amin+(len(self.ranges)-1)*self.inc/2
        if not self.inc:return False
        a=centre+math.atan2(math.sin(a-centre),math.cos(a-centre))
        index=round((a-self.amin)/self.inc)
        full=abs(self.inc)*len(self.ranges)>=2*math.pi-abs(self.inc)*2
        def value_at(i):
            if full:i%=len(self.ranges)
            if not 0<=i<len(self.ranges):return None
            value=self.ranges[i]
            return value if math.isfinite(value) and self.minimum<=value<=self.maximum else None
        if value_at(index) is not None or (not full and not 0<=index<len(self.ranges)):return False
        boundaries=[]
        for direction in (-1,1):
            for step in range(1,math.ceil(math.radians(22)/abs(self.inc))+1):
                value=value_at(index+direction*step)
                if value is not None:
                    boundaries.append((step,value));break
            else:return False
        if min(item[1] for item in boundaries)<min_boundary_range:return False
        span=sum(item[0] for item in boundaries)*abs(self.inc)
        if min_boundary_range==0. and span<=math.radians(12):return True
        model=self.self_model
        distance=math.hypot(x-p['x'],y-p['y'])
        if (span>math.radians(22) or model is None or not model.shadowed(x,y)
                or min(item[1] for item in boundaries)<distance+.04):return False
        # Two edge beams allow only angular discretisation at mask boundaries.
        # A gap extending beyond one registered post's silhouette is rejected.
        first=index-boundaries[0][0]+1
        last=index+boundaries[1][0]-1
        interior=range(first+2,last-1)
        # A hole of only 1-3 rays has no interior beyond the edge beams: the post shadow already
        # verified above (shadowed, both flanks past the sample) is the whole explanation.
        if not interior:return True
        for post in model.posts:
            explained=True
            for i in interior:
                angle=p['a']+self.amin+i*self.inc
                entry=post.ray_entry((p['x'],p['y']),(math.cos(angle),math.sin(angle)),model.margin)
                if entry is None or entry>=distance:
                    explained=False;break
            if explained:return True
        return False

    def direction_clear(self,linear,known_free=None,post_gap_free=None):
        """Observe the complete travel-side corridor to 50 cm from the centre."""
        if abs(linear)<1e-6:return True,'clear'
        if not self.healthy:return False,'insufficient_scan'
        sign=1 if linear>0 else -1
        extent=self.geometry.front_limit if sign>0 else self.geometry.rear_limit
        for depth in (.30,.40,extent):
            half_width=self.geometry.front_half_width
            cx=cy=0.
            if self.geometry.shape=='cylinder':
                # The travel-side sample must fit the circular stop area.
                # A rectangular .50 by .405 sample would require .644 m
                # clearance even before the separate swept-body check.
                radius=self.geometry.other_limit
                half_width=min(half_width,math.sqrt(max(0.,radius**2-depth**2)))
                cx=self.geometry.radial_reference_x
                cy=self.geometry.radial_reference_y
            for i in range(7):
                x=cx+sign*depth
                y=cy+half_width*(i/3-1)
                if not self.observed(x,y,margin=0.):
                    if known_free is not None and self.bounded_gap(x,y) and known_free(x,y):continue
                    # Corroborate only a registered support-post shadow with clear flanks.
                    required=self.geometry.turn_radius+abs(linear)*.8+math.hypot(self.laser['x'],self.laser['y'])+.04
                    if (post_gap_free is not None and linear>0 and self.self_model is not None
                            and self.self_model.shadowed(x,y)
                            and self.bounded_gap(x,y,min_boundary_range=required)
                            and post_gap_free()):
                        continue
                    self.unobserved=(x,y)  # diagnostics only: which sample was not seen
                    return False,'travel_direction_unobserved'
        return True,'clear'

    def allows(self,linear,angular,known_free=None,post_gap_free=None):
        if not self.healthy:return False,'最新スキャンの全周データが不足しています'
        clear,reason=motion_clear(self.points,linear,angular,self.geometry)
        if not clear:return False,reason
        clear,reason=self.direction_clear(linear,known_free=known_free,post_gap_free=post_gap_free)
        if not clear:return False,reason
        g=self.geometry
        # A circular footprint occupies the same space during pure rotation.
        # Keep the scan-health and obstacle checks above; there is no new swept area.
        if abs(linear)<1e-6 and (abs(angular)<1e-6 or g.shape=='cylinder'):
            return True,'clear'
        # Sample the complete future body, not only its centre or route line.
        extent=max(g.width,g.length)/2+g.margin if g.shape=='square' else g.cylinder_radius+g.margin
        n=math.ceil(2*extent/.06)
        body=[(-extent+2*extent*i/n,-extent+2*extent*j/n) for i in range(n+1) for j in range(n+1)]
        body=[(x,y) for x,y in body if g.inside_body(x,y,g.margin)]
        for dt in (.25,.5,.8):
            a=angular*dt;c,s=math.cos(a),math.sin(a)
            if abs(angular)<1e-6:px,py=linear*dt,0.
            else:px,py=linear/angular*s,linear/angular*(1-c)
            for x,y in body:
                bx,by=px+c*x-s*y,py+s*x+c*y
                # Space occupied by the current physical body is already known.
                if g.inside_body(bx,by,g.margin):continue
                if self.observed(bx,by):continue
                map_support=known_free is not None and known_free(bx,by)
                if self.self_model is not None and self.self_model.shadowed(bx,by):
                    map_support=map_support and self.bounded_gap(bx,by)
                if not map_support:
                    self.unobserved=(bx,by)  # diagnostics only: which sample was not seen
                    return False,'進行方向の空間をスキャンで確認できません'
        return True,'clear'
