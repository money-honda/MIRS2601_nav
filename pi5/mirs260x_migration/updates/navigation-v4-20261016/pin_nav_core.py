"""Map geometry and bounded path tracking, independent of ROS and HTTP."""
import heapq,math
import numpy as np
from robot_geometry import GEOMETRY,motion_clear
from navigation_policy import route_obstacle,REVERSE_DISTANCE

def wrap(a): return math.atan2(math.sin(a),math.cos(a))

class Grid:
    def __init__(self,info,data,radius=None,allow_unknown=True,obstacles=()):
        if radius is None:radius=GEOMETRY.turn_radius
        self.allow_unknown=allow_unknown
        self.w=int(info['width']); self.h=int(info['height']); self.r=float(info['resolution'])
        if self.w<1 or self.h<1 or self.w*self.h>500000 or not .01<=self.r<=.2:
            raise ValueError('地図のサイズまたは解像度に対応していません')
        q=info['origin']['orientation']
        if abs(q.get('z',0))>1e-6 or abs(q.get('w',1)-1)>1e-6: raise ValueError('地図の原点が回転しています')
        self.ox=info['origin']['position']['x'];self.oy=info['origin']['position']['y']
        if len(data)!=self.w*self.h: raise ValueError('地図データが不完全です')
        values=np.asarray(data).reshape(self.h,self.w)
        self.unknown=values<0
        self.known_free=values==0
        free=(values<50) if allow_unknown else (values==0)
        for point in obstacles:
            x,y=self.cell(point)
            if 0<=x<self.w and 0<=y<self.h:free[y,x]=False
        self.safe=free.copy(); cells=math.ceil(radius/self.r)
        padded=np.pad(free,cells,constant_values=False)
        for dy in range(-cells,cells+1):
            for dx in range(-cells,cells+1):
                if math.hypot(dx,dy)*self.r>radius+self.r*.71: continue
                self.safe &= padded[cells+dy:cells+dy+self.h,cells+dx:cells+dx+self.w]
    def cell(self,p): return math.floor((p[0]-self.ox)/self.r),math.floor((p[1]-self.oy)/self.r)
    def world(self,c):return self.ox+(c[0]+.5)*self.r,self.oy+(c[1]+.5)*self.r
    def clear(self,c):return 0<=c[0]<self.w and 0<=c[1]<self.h and bool(self.safe[c[1],c[0]])
    def observed_free(self,p):
        """Corroborate a local laser hole using a fully observed map patch."""
        x,y=self.cell(p)
        return (self.clear((x,y)) and x>0 and y>0 and x<self.w-1 and y<self.h-1 and
                bool(np.all(self.known_free[y-1:y+2,x-1:x+2])))
    def segment(self,a,b):
        d=math.dist(a,b); count=max(1,math.ceil(d/(self.r*.4)))
        previous=self.cell(a)
        for i in range(count+1):
            cell=self.cell((a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count))
            if not self.clear(cell):return False
            if cell[0]!=previous[0] and cell[1]!=previous[1]:
                if not self.clear((cell[0],previous[1])) or not self.clear((previous[0],cell[1])):return False
            previous=cell
        return True
    def plan(self,start,goal):
        a=self.cell(start);b=self.cell(goal)
        if not self.clear(a): raise ValueError('機体の周囲に旋回に必要な空間がありません')
        if not self.clear(b): raise ValueError('目的地が障害物または地図の外周に近すぎます')
        if math.dist(start,goal)>5: raise ValueError('まず現在位置から5m以内を指定してください')
        # Prefer the exact start-to-goal line when the full inflated footprint fits.
        if self.segment(start,goal):return [list(start),list(goal)]
        queue=[(math.dist(a,b),0,a)];cost={a:0};parent={};expanded=0
        while queue:
            _,g,c=heapq.heappop(queue)
            if g!=cost.get(c):continue
            if c==b:break
            expanded+=1
            if expanded>150000:raise ValueError('経路の探索上限に達しました')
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
            j=min(len(raw)-1,i+30)
            while j>i+1 and not self.segment(raw[i],raw[j]): j-=1
            path.append(raw[j]);i=j
        length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
        if length>12: raise ValueError('経路が長すぎます。近い目的地を指定してください')
        return [list(p) for p in path]

def choose_direction(pose,path):
    """Reverse only a direct route of at most 1 m selected at command start."""
    if len(path)!=2 or math.dist(path[0],path[-1])>REVERSE_DISTANCE+1e-9:return 1
    error=wrap(math.atan2(path[-1][1]-pose['y'],path[-1][0]-pose['x'])-pose['a'])
    return -1 if abs(error)>math.pi/2+.05 else 1


def follow(pose,path,index,grid,max_speed=.10,direction=1,arrival_tolerance=.12):
    pos=(pose['x'],pose['y']);goal=path[-1];distance=math.dist(pos,goal)
    if distance<=arrival_tolerance:return 0.,0.,len(path)-1,True
    while index<len(path)-1 and math.dist(pos,path[index])<.16 and grid.segment(pos,path[index+1]):index+=1
    target=path[index]
    if not grid.segment(pos,target):raise ValueError('経路上に障害物があります')
    error=wrap(math.atan2(target[1]-pos[1],target[0]-pos[0])-pose['a']+(math.pi if direction<0 else 0.))
    angular=0. if abs(error)<.02 else max(-.25,min(.25,.9*error))
    # Slow before intermediate corners as well as at the final destination.
    remaining=min(distance,math.dist(pos,target))
    linear=0. if abs(error)>.25 else direction*min(max_speed,.35*remaining)
    return linear,angular,index,False


def avoidance_path(pose,goal,grid,points,geometry=GEOMETRY,lookahead=.5):
    """A side waypoint changes the initial heading when a front return blocks it.

    A* alone can keep choosing a geometrically clear route inside the front
    stop zone. Check the initial departure against that same directional zone.
    """
    if not motion_clear(points,0,.2,geometry)[0]:
        raise ValueError('迂回のために旋回する空間がありません')
    start=(pose['x'],pose['y']);candidates=[]
    for degrees in (35,-35,60,-60,90,-90,120,-120):
        turn=math.radians(degrees);angle=pose['a']+turn
        c,s=math.cos(turn),math.sin(turn)
        rotated=[(c*x+s*y,-s*x+c*y) for x,y in points]
        if not motion_clear(rotated,.1,0,geometry)[0]:continue
        if route_obstacle(rotated,distance=lookahead):continue
        for length in (.65,1.0,1.5,2.2):
            waypoint=(start[0]+length*math.cos(angle),start[1]+length*math.sin(angle))
            if not grid.segment(start,waypoint):continue
            try:tail=grid.plan(waypoint,goal)
            except ValueError:continue
            path=[list(start),list(waypoint)]+tail[1:]
            distance=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
            if distance<=12:candidates.append((distance+.12*abs(turn),path))
    if not candidates:raise ValueError('左右に迂回できる経路を確認できません')
    return min(candidates,key=lambda item:item[0])[1]
