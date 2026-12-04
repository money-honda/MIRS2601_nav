"""Registered robot parts only; removed returns remain unobserved, never free."""
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import json
import math
import os
from pathlib import Path
from robot_geometry import GEOMETRY


def finite(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Self-filter geometry must be finite')
    return float(value)


@dataclass(frozen=True)
class Post:
    name: str
    x: float
    y: float
    width: float
    depth: float
    orientation_unknown: bool = False
    mask_shape: str = 'circle'
    mask_size_m: float | None = None
    mask_radius_m: float | None = None

    def enclosing_radius(self, margin):
        return math.hypot(self.width, self.depth)/2+margin

    def exclusion_radius(self, margin):
        return self.mask_radius_m if self.mask_radius_m is not None else self.enclosing_radius(margin)

    def bounds(self, margin):
        if self.mask_radius_m is not None:
            radius = self.mask_radius_m
            return (self.x-radius, self.y-radius, self.x+radius, self.y+radius)
        if self.mask_size_m is not None:
            half=self.mask_size_m/2
            return (self.x-half,self.y-half,self.x+half,self.y+half)
        return self.physical_bounds(margin)

    def physical_bounds(self, margin):
        if self.orientation_unknown:
            radius = self.enclosing_radius(margin)
            return (self.x-radius, self.y-radius, self.x+radius, self.y+radius)
        return (self.x-self.depth/2-margin, self.y-self.width/2-margin,
                self.x+self.depth/2+margin, self.y+self.width/2+margin)

    def contains(self, x, y, margin):
        if self.orientation_unknown and self.mask_shape == 'circle':
            distance = math.hypot(x-self.x, y-self.y)
            radius = self.exclusion_radius(margin)
            return distance <= radius or math.isclose(distance, radius, rel_tol=0., abs_tol=1e-12)
        x0, y0, x1, y1 = self.bounds(margin)
        return x0 <= x <= x1 and y0 <= y <= y1

    def ray_entry(self, origin, direction, margin):
        if self.orientation_unknown and self.mask_shape == 'circle':
            # Use the same bounded circle for point removal and visibility.
            ox, oy = origin[0]-self.x, origin[1]-self.y
            projection = ox*direction[0]+oy*direction[1]
            discriminant = projection*projection-(ox*ox+oy*oy-self.exclusion_radius(margin)**2)
            if discriminant < 0: return None
            distance = math.sqrt(max(0., discriminant))
            return max(0., -projection-distance) if -projection+distance >= 0 else None
        x0, y0, x1, y1 = self.bounds(margin)
        low, high = 0., math.inf
        for o, d, lo, hi in zip(origin, direction, (x0, y0), (x1, y1)):
            if abs(d) < 1e-12:
                if not lo <= o <= hi: return None
                continue
            a, b = sorted(((lo-o)/d, (hi-o)/d))
            low, high = max(low, a), min(high, b)
            if high < low: return None
        return low if high >= low else None


@dataclass(frozen=True)
class RearCableZone:
    """Explicit rear cable rectangle in base_link, centred on the LiDAR."""
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    name: str = 'rear_cable_zone'

    def contains(self,x,y):
        return (self.x_min-1e-12<=x<=self.x_max+1e-12 and
                self.y_min-1e-12<=y<=self.y_max+1e-12)

    def ray_entry(self,origin,direction):
        low,high=0.,math.inf
        for o,d,lo,hi in zip(origin,direction,(self.x_min,self.y_min),(self.x_max,self.y_max)):
            if abs(d)<1e-12:
                if not lo<=o<=hi:return None
                continue
            a,b=sorted(((lo-o)/d,(hi-o)/d))
            low,high=max(low,a),min(high,b)
            if high<low:return None
        return low if high>=low else None


class SelfFilterModel:
    def __init__(self, data):
        if data.get('schema_version') != 1 or data.get('enabled') is not True:
            raise ValueError('Expected an explicitly enabled self-filter profile')
        self.frame_id = data['frame_id']
        if not isinstance(self.frame_id, str) or not self.frame_id or self.frame_id.startswith('/'):
            raise ValueError('Invalid self-filter laser frame')
        self.laser = tuple(finite(v) for v in data['laser_pose'])
        if len(self.laser) != 3 or math.hypot(*self.laser[:2]) > .15:
            raise ValueError('Invalid self-filter laser pose')
        self.margin = finite(data['tolerance_m'])
        # Physical tolerance stays capped at 15 mm. An explicitly requested
        # circular exclusion radius is validated independently below.
        if not 0 <= self.margin <= .015: raise ValueError('Self-filter tolerance too broad')
        columns = data['posts']
        if not 1 <= len(columns) <= 4: raise ValueError('Invalid post count')
        self.posts = []
        for column in columns:
            unknown = column.get('orientation_unknown', False)
            if type(unknown) is not bool: raise ValueError('Invalid post orientation flag')
            shape = column.get('mask_shape', 'circle')
            if shape not in ('circle', 'box'): raise ValueError('Invalid post mask shape')
            mask_size=column.get('mask_size_m')
            if mask_size is not None:
                mask_size=finite(mask_size)
                if shape!='box' or not .02<=mask_size<=.12:
                    raise ValueError('Explicit post box must be between 20 and 120 mm')
            mask_radius=column.get('mask_radius_m')
            if mask_radius is not None:
                mask_radius=finite(mask_radius)
                # 2026-10-31: user explicitly requested 40 mm around each post.
                if shape!='circle' or not unknown or mask_size is not None or not 0<mask_radius<=.04:
                    raise ValueError('Explicit post circle radius must be at most 40 mm')
            post = Post(str(column['name']), *(finite(column[k]) for k in ('x', 'y', 'width', 'depth')), unknown, shape, mask_size, mask_radius)
            if not .005 <= post.width <= .08 or not .005 <= post.depth <= .08:
                raise ValueError('Invalid physical post size')
            box = post.physical_bounds(self.margin)
            if not all(GEOMETRY.inside_body(x, y, GEOMETRY.margin) for x in (box[0], box[2]) for y in (box[1], box[3])):
                raise ValueError('A post exclusion must stay inside the registered robot footprint')
            if mask_radius is not None:
                if mask_radius<post.enclosing_radius(self.margin):
                    raise ValueError('Explicit post circle must cover the physical post and tolerance')
                if GEOMETRY.shape=='cylinder':
                    fits=math.hypot(post.x,post.y)+mask_radius<=GEOMETRY.cylinder_radius+GEOMETRY.margin
                else:
                    bounds=post.bounds(self.margin)
                    fits=all(GEOMETRY.inside_body(x,y,GEOMETRY.margin)
                             for x in (bounds[0],bounds[2]) for y in (bounds[1],bounds[3]))
                if not fits:
                    raise ValueError('Explicit post circle is outside the registered robot footprint')
            if mask_size is not None:
                if mask_size<2*post.enclosing_radius(self.margin):
                    raise ValueError('Explicit post mask must cover the physical post and tolerance')
                # The user's 120 mm mask may extend past the physical body.
                # Validate physical placement separately and cap every mask.
                bounds=post.bounds(self.margin)
                if not all(GEOMETRY.inside_body(x,y,GEOMETRY.margin+.06)
                           for x in (bounds[0],bounds[2]) for y in (bounds[1],bounds[3])):
                    raise ValueError('Explicit post mask is outside the bounded self-filter area')
            if post.contains(*self.laser[:2], self.margin): raise ValueError('Post overlaps laser origin')
            self.posts.append(post)
        if len({p.name for p in self.posts}) != len(self.posts): raise ValueError('Duplicate post name')
        self.posts = tuple(self.posts)
        self.rear_cable_zone=None
        cable=data.get('rear_cable_exclusion')
        if cable is not None:
            if type(cable.get('enabled')) is not bool:raise ValueError('Rear cable enable flag must be boolean')
            if cable['enabled']:
                import navigation_policy as policy
                if getattr(policy,'REVERSE_ENABLED',True) is not False:
                    raise ValueError('Rear cable exclusion requires forward-only navigation and guard')
                near,far,half=(finite(cable[k]) for k in ('rear_start_m','rear_end_m','half_width_m'))
                # User-authorized maximum rectangle: rear 20-45 cm, width 50 cm.
                if not .20<=near<far<=.45 or not 0<half<=.25:
                    raise ValueError('Rear cable exclusion exceeds the registered rear rectangle')
                lx,ly,_=self.laser
                self.rear_cable_zone=RearCableZone(lx-far,lx-near,ly-half,ly+half)
                if any(p.name==self.rear_cable_zone.name for p in self.posts):
                    raise ValueError('Duplicate cable exclusion name')
        self.digest = hashlib.sha256(json.dumps(data, sort_keys=True, separators=(',', ':')).encode()).hexdigest()

    def matches_pose(self, pose):
        try:
            x, y, a = (finite(pose[k]) for k in ('x', 'y', 'a'))
        except (KeyError, ValueError, TypeError): return False
        return (math.hypot(x-self.laser[0], y-self.laser[1]) <= .002
                and abs(math.atan2(math.sin(a-self.laser[2]), math.cos(a-self.laser[2]))) <= math.radians(.5))

    def shadowed(self, x, y):
        dx, dy = x-self.laser[0], y-self.laser[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-9: return False
        direction = (dx/distance, dy/distance)
        if any((entry := p.ray_entry(self.laser[:2], direction, self.margin)) is not None
               and entry < distance for p in self.posts):return True
        cable=self.rear_cable_zone
        if cable is not None:
            entry=cable.ray_entry(self.laser[:2],direction)
            if entry is not None and entry<=distance+1e-12:return True
        return False

    def filter(self, ranges, angle_min, increment, range_min, range_max):
        if not 16 <= len(ranges) <= 20000: raise ValueError('Invalid scan length')
        for v in (angle_min, increment, range_min, range_max): finite(v)
        if not increment or abs(increment)*len(ranges) > 2*math.pi+.1 or not 0 < range_min < range_max:
            raise ValueError('Invalid scan geometry')
        output = list(ranges); indices = []; counts = {p.name: 0 for p in self.posts}
        if self.rear_cable_zone is not None:counts[self.rear_cable_zone.name]=0
        lx, ly, yaw = self.laser
        for i, distance in enumerate(ranges):
            if not math.isfinite(distance) or not range_min <= distance <= range_max: continue
            angle = yaw+angle_min+i*increment
            x, y = lx+distance*math.cos(angle), ly+distance*math.sin(angle)
            for post in self.posts:
                if post.contains(x, y, self.margin):
                    output[i] = math.nan; indices.append(i); counts[post.name] += 1
                    break
            else:
                cable=self.rear_cable_zone
                if cable is not None and cable.contains(x,y):
                    output[i]=math.nan;indices.append(i);counts[cable.name]+=1
        return output, indices, counts


def load_model(path):
    data = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    if data.get('enabled') is False: return None
    return SelfFilterModel(data)


@lru_cache(maxsize=4)
def _load_active(path, explicit):
    p = Path(path)
    if not p.exists() and not explicit: return None
    return load_model(p)


def active_model():
    explicit = os.environ.get('MIRS_SELF_FILTER_CONFIG')
    return _load_active(explicit or str(Path(__file__).with_name('self_filter_config.json')), bool(explicit))
