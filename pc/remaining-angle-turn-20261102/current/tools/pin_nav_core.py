"""Map geometry and bounded path tracking, independent of ROS and HTTP."""
import heapq,math,time
import numpy as np
from robot_geometry import GEOMETRY,motion_clear
from virtual_walls import rasterize as rasterize_walls
from navigation_policy import route_obstacle,REVERSE_DISTANCE
import navigation_policy as policy

def wrap(a): return math.atan2(math.sin(a),math.cos(a))


def planning_bounds(start,goal=None,margin=3.):
    """A local planning window; cells outside the received map remain unknown."""
    points=[start] if goal is None else [start,goal]
    if (not math.isfinite(margin) or margin<=0 or
            any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in points)):
        raise ValueError('経路の範囲を確認できません')
    return (min(p[0] for p in points)-margin,min(p[1] for p in points)-margin,
            max(p[0] for p in points)+margin,max(p[1] for p in points)+margin)


class Grid:
    def __init__(self,info,data,radius=None,allow_unknown=True,obstacles=(),planning_bounds=None,ignore_obstacles=None,forbidden_walls=()):
        if ignore_obstacles is None:ignore_obstacles=not policy.OBSTACLE_STOP_ENABLED
        self.ignore_obstacles=ignore_obstacles
        self.forbidden_walls=forbidden_walls
        if radius is None:radius=GEOMETRY.turn_radius
        self.allow_unknown=allow_unknown
        source_w=int(info['width']);source_h=int(info['height']);self.r=float(info['resolution'])
        if (source_w<1 or source_h<1 or source_w*source_h>4000000 or
                not .01<=self.r<=.2 or not math.isfinite(radius) or radius<0):
            raise ValueError('地図のサイズまたは解像度に対応していません')
        q=info['origin']['orientation']
        if abs(q.get('z',0))>1e-6 or abs(q.get('w',1)-1)>1e-6: raise ValueError('地図の原点が回転しています')
        source_x=info['origin']['position']['x'];source_y=info['origin']['position']['y']
        if not all(math.isfinite(v) for v in (source_x,source_y)):
            raise ValueError('地図の原点を確認できません')
        if len(data)!=source_w*source_h: raise ValueError('地図データが不完全です')
        left=bottom=0;right=source_w;top=source_h
        if planning_bounds is not None:
            if (len(planning_bounds)!=4 or not all(math.isfinite(v) for v in planning_bounds) or
                    planning_bounds[0]>=planning_bounds[2] or planning_bounds[1]>=planning_bounds[3]):
                raise ValueError('経路の範囲を確認できません')
            left=math.floor((planning_bounds[0]-source_x)/self.r)
            bottom=math.floor((planning_bounds[1]-source_y)/self.r)
            right=math.ceil((planning_bounds[2]-source_x)/self.r)
            top=math.ceil((planning_bounds[3]-source_y)/self.r)
        self.w=right-left;self.h=top-bottom
        if self.w*self.h>1500000:
            raise ValueError('経路の範囲が広すぎます。近い目的地を指定してください')
        self.ox=source_x+left*self.r;self.oy=source_y+bottom*self.r
        self.bounds=(self.ox,self.oy,self.ox+self.w*self.r,self.oy+self.h*self.r)
        # Copy only the overlap into an independent, grid-aligned local window.
        # Padding can be traversed cautiously, but can never prove a laser gap free.
        source=np.asarray(data,dtype=np.int8).reshape(source_h,source_w)
        values=np.full((self.h,self.w),-1,dtype=np.int8)
        x0=max(0,left);x1=min(source_w,right);y0=max(0,bottom);y1=min(source_h,top)
        if x0<x1 and y0<y1:
            values[y0-bottom:y1-bottom,x0-left:x1-left]=source[y0:y1,x0:x1]
        self.unknown=values<0
        self.known_free=values==0
        forbidden_cells=rasterize_walls(forbidden_walls,(self.ox,self.oy),self.r,self.w,self.h)
        # Virtual walls are hard planner constraints, independent of sensor-stop policy.
        free=np.ones(values.shape,dtype=bool) if ignore_obstacles else ((values<50) if allow_unknown else (values==0))
        for x,y in forbidden_cells:
            if 0<=x<self.w and 0<=y<self.h:free[y,x]=False
        for point in (() if ignore_obstacles else obstacles):
            x,y=self.cell(point)
            if 0<=x<self.w and 0<=y<self.h:free[y,x]=False
        # Uninflated evidence for sampled body points also rejects live hits
        # that contradict an older free map cell.
        self.local_free=self.known_free & free
        self.safe=free.copy()
        # OFF has no obstacle or map-edge clearance requirement. Keep the
        # sensed map/known_free intact, but do not inflate planning boundaries.
        if self.ignore_obstacles and not forbidden_walls:return
        cells=math.ceil(radius/self.r)
        padded=np.pad(free,cells,constant_values=self.ignore_obstacles)
        for dy in range(-cells,cells+1):
            for dx in range(-cells,cells+1):
                if math.hypot(dx,dy)*self.r>radius+self.r*.71: continue
                self.safe &= padded[cells+dy:cells+dy+self.h,cells+dx:cells+dx+self.w]
    def cell(self,p): return math.floor((p[0]-self.ox)/self.r),math.floor((p[1]-self.oy)/self.r)
    def world(self,c):return self.ox+(c[0]+.5)*self.r,self.oy+(c[1]+.5)*self.r
    def clear(self,c):return 0<=c[0]<self.w and 0<=c[1]<self.h and bool(self.safe[c[1],c[0]])
    def observed_free(self,p):
        """Corroborate a sampled body point using an explicitly free map patch.

        Samples already cover the swept footprint. Applying centre-planning
        inflation again here adds a second robot radius around each sample.
        Keep inflation for clear/segment/plan, and reject any unknown or
        occupied cell in this sample's complete 3 by 3 patch.
        """
        x,y=self.cell(p)
        return (x>0 and y>0 and x<self.w-1 and y<self.h-1 and
                bool(np.all(self.local_free[y-1:y+2,x-1:x+2])))
    def segment(self,a,b):
        if self.ignore_obstacles and not self.forbidden_walls:
            return all(len(p)==2 and all(math.isfinite(v) for v in p) for p in (a,b))
        d=math.dist(a,b); count=max(1,math.ceil(d/(self.r*.4)))
        previous=self.cell(a)
        for i in range(count+1):
            cell=self.cell((a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count))
            if not self.clear(cell):return False
            if cell[0]!=previous[0] and cell[1]!=previous[1]:
                if not self.clear((cell[0],previous[1])) or not self.clear((previous[0],cell[1])):return False
            previous=cell
        return True
    def plan(self,start,goal,max_distance=None,time_budget=.4,max_path_length=None):
        began=time.monotonic()
        if not math.isfinite(time_budget) or time_budget<=0:
            raise ValueError('経路の探索時間の上限に達しました。別の目的地を指定してください')
        deadline=began+time_budget
        if max_distance is None:max_distance=policy.MAX_GOAL_DISTANCE
        if max_path_length is None:max_path_length=policy.MAX_PATH_LENGTH
        if (any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in (start,goal)) or
                not math.isfinite(max_distance) or max_distance<=0 or
                not math.isfinite(max_path_length) or max_path_length<=0):
            raise ValueError('有効な目的地を指定してください')
        if math.dist(start,goal)>max_distance:
            raise ValueError(f'現在位置から{max_distance:g}m以内を指定してください')
        if math.dist(start,goal)>max_path_length+1e-9:
            raise ValueError('経路が長すぎます。近い目的地を指定してください')
        # Diagnostic OFF mode permits a direct path even if the current cell
        # is occupied, unknown, on the map edge, or outside the map extent.
        # Input, distance and execution limits remain active above this branch.
        if self.ignore_obstacles and not self.forbidden_walls:return [list(start),list(goal)]
        a=self.cell(start);b=self.cell(goal)
        if not self.clear(a): raise ValueError('機体の周囲に旋回に必要な空間がありません')
        if not self.clear(b): raise ValueError('目的地が障害物または地図の外周に近すぎます')
        # Prefer the exact start-to-goal line when the full inflated footprint fits.
        if self.segment(start,goal):
            if time.monotonic()>deadline:
                raise ValueError('経路の探索時間の上限に達しました。別の目的地を指定してください')
            return [list(start),list(goal)]
        queue=[(math.dist(a,b),0,a)];cost={a:0};parent={};expanded=0
        while queue:
            _,g,c=heapq.heappop(queue)
            if g!=cost.get(c):continue
            if c==b:break
            expanded+=1
            if expanded>400000:raise ValueError('経路の探索上限に達しました')
            if expanded%256==0 and time.monotonic()>deadline:
                raise ValueError('経路の探索時間の上限に達しました。別の目的地を指定してください')
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                n=(c[0]+dx,c[1]+dy)
                if not self.clear(n):continue
                if dx and dy and (not self.clear((c[0]+dx,c[1])) or not self.clear((c[0],c[1]+dy))):continue
                ng=g+math.hypot(dx,dy)*(1.15 if self.unknown[n[1],n[0]] else 1.)
                if ng<cost.get(n,math.inf):
                    cost[n]=ng;parent[n]=c;heapq.heappush(queue,(ng+math.dist(n,b),ng,n))
        if b not in cost: raise ValueError('障害物を避ける経路が見つかりません')
        cells=[b]
        while cells[-1]!=a:cells.append(parent[cells[-1]])
        raw=[tuple(start)]+[self.world(c) for c in reversed(cells)]+[tuple(goal)]
        path=[raw[0]];i=0
        while i<len(raw)-1:
            if time.monotonic()>deadline:
                raise ValueError('経路の探索時間の上限に達しました。別の目的地を指定してください')
            j=min(len(raw)-1,i+30)
            while j>i+1 and not self.segment(raw[i],raw[j]): j-=1
            path.append(raw[j]);i=j
        length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
        if length>max_path_length+1e-9: raise ValueError('経路が長すぎます。近い目的地を指定してください')
        return [list(p) for p in path]

def choose_direction(pose,path):
    """Turn towards every goal when the shared policy prohibits reversing."""
    if not policy.REVERSE_ENABLED:return 1
    if len(path)!=2 or math.dist(path[0],path[-1])>REVERSE_DISTANCE+1e-9:return 1
    error=wrap(math.atan2(path[-1][1]-pose['y'],path[-1][0]-pose['x'])-pose['a'])
    return -1 if abs(error)>math.pi/2+.05 else 1


def heading_velocity(error,turning_in_place):
    """Preserve useful turning output without amplifying gentle steering."""
    if not math.isfinite(error):raise ValueError('向きの誤差を確認できません')
    if abs(error)<policy.HEADING_TOLERANCE_RAD:return 0.
    minimum=policy.MIN_TURN_ANGULAR_SPEED if turning_in_place else 0.
    magnitude=min(policy.MAX_ANGULAR_SPEED,max(minimum,.9*abs(error)))
    return math.copysign(magnitude,error)


def follow(pose,path,index,grid,max_speed=None,direction=1,arrival_tolerance=.12):
    if max_speed is None:max_speed=policy.MAX_LINEAR_SPEED
    if not math.isfinite(max_speed):raise ValueError('速度の上限が不正です')
    max_speed=max(0.,min(max_speed,policy.MAX_LINEAR_SPEED))
    # A stale route's reverse flag must not produce backward wheel commands.
    if not policy.REVERSE_ENABLED:
        direction=1
        max_speed=max(0.,max_speed)
    pos=(pose['x'],pose['y']);goal=path[-1];distance=math.dist(pos,goal)
    if distance<=arrival_tolerance:return 0.,0.,len(path)-1,True
    while index<len(path)-1 and math.dist(pos,path[index])<.16 and grid.segment(pos,path[index+1]):index+=1
    target=path[index]
    if not grid.segment(pos,target):raise ValueError('経路上に障害物があります')
    error=wrap(math.atan2(target[1]-pos[1],target[0]-pos[0])-pose['a']+(math.pi if direction<0 else 0.))
    turning_in_place=abs(error)>policy.TURN_IN_PLACE_THRESHOLD_RAD
    angular=heading_velocity(error,turning_in_place)
    # Slow before intermediate corners as well as at the final destination.
    remaining=min(distance,math.dist(pos,target))
    # Shared running target limits; acceleration and zero stops are separate.
    linear=0. if turning_in_place else direction*min(max_speed,max(policy.MIN_LINEAR_SPEED,.35*remaining))
    return linear,angular,index,False


def avoidance_path(pose,goal,grid,points,geometry=GEOMETRY,lookahead=.5):
    """A side waypoint changes the initial heading when a front return blocks it.

    A* alone can keep choosing a geometrically clear route inside the front
    stop zone. Check the initial departure against that same directional zone.
    """
    deadline=time.monotonic()+.4
    if not motion_clear(points,0,.2,geometry)[0]:
        raise ValueError('迂回のために旋回する空間がありません')
    start=(pose['x'],pose['y']);candidates=[]
    for degrees in (35,-35,60,-60,90,-90,120,-120):
        if time.monotonic()>=deadline:break
        turn=math.radians(degrees);angle=pose['a']+turn
        c,s=math.cos(turn),math.sin(turn)
        rotated=[(c*x+s*y,-s*x+c*y) for x,y in points]
        if not motion_clear(rotated,.1,0,geometry)[0]:continue
        if route_obstacle(rotated,distance=lookahead):continue
        for length in (.65,1.0,1.5,2.2):
            if time.monotonic()>=deadline:break
            waypoint=(start[0]+length*math.cos(angle),start[1]+length*math.sin(angle))
            if not grid.segment(start,waypoint):continue
            remaining=deadline-time.monotonic()
            if remaining<=0:break
            try:tail=grid.plan(waypoint,goal,max_distance=policy.MAX_PATH_LENGTH,time_budget=remaining)
            except ValueError:continue
            if time.monotonic()>deadline:break
            path=[list(start),list(waypoint)]+tail[1:]
            distance=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
            if distance<=policy.MAX_PATH_LENGTH:candidates.append((distance+.12*abs(turn),path))
    if not candidates:raise ValueError('左右に迂回できる経路を確認できません')
    return min(candidates,key=lambda item:item[0])[1]
