"""Clear occupied cells only after continuous measured free-space evidence."""
import math

def ray_cells(x0,y0,x1,y1):
    dx=abs(x1-x0); sx=1 if x0<x1 else -1
    dy=-abs(y1-y0); sy=1 if y0<y1 else -1
    error=dx+dy
    while True:
        yield x0,y0
        if x0==x1 and y0==y1: break
        twice=2*error
        if twice>=dy: error+=dy; x0+=sx
        if twice<=dx: error+=dx; y0+=sy

class ClearEvidence:
    def __init__(self,seconds=10.0,max_gap=1.2):
        self.seconds=seconds; self.max_gap=max_gap
        self.evidence={}; self.cleared=set(); self.geometry=None
    def configure(self,width,height,resolution,ox,oy):
        geometry=(width,height,resolution,ox,oy)
        if geometry!=self.geometry:
            self.evidence.clear(); self.cleared.clear(); self.geometry=geometry
        self.width=width; self.height=height; self.resolution=resolution; self.ox=ox; self.oy=oy
    def index(self,x,y):
        if 0<=x<self.width and 0<=y<self.height: return y*self.width+x
        return None
    def observe(self,data,pose,ranges,angle_min,angle_increment,range_min,range_max,stamp):
        r=self.resolution
        cell=lambda x,y:(math.floor((x-self.ox)/r),math.floor((y-self.oy)/r))
        sx,sy=cell(pose['x'],pose['y'])
        free=set(); hits=set()
        for i,d in enumerate(ranges):
            if i%4 or not math.isfinite(d) or not range_min<=d<min(range_max,20.0): continue
            angle=pose['a']+angle_min+i*angle_increment
            ex,ey=cell(pose['x']+d*math.cos(angle),pose['y']+d*math.sin(angle))
            # Protect a one-cell margin around returns against range/pose jitter.
            for dx in (-1,0,1):
                for dy in (-1,0,1):
                    idx=self.index(ex+dx,ey+dy)
                    if idx is not None: hits.add(idx)
            for x,y in ray_cells(sx,sy,ex,ey):
                idx=self.index(x,y)
                if idx is not None and (data[idx]>=50 or idx in self.cleared): free.add(idx)
        free-=hits
        for idx in hits:
            self.evidence.pop(idx,None); self.cleared.discard(idx)
        for idx in list(self.evidence):
            if idx not in free: del self.evidence[idx]
        for idx in free:
            begin,last=self.evidence.get(idx,(stamp,stamp))
            if stamp<last or stamp-last>self.max_gap: begin=stamp
            self.evidence[idx]=(begin,stamp)
            if stamp-begin>=self.seconds: self.cleared.add(idx)
    def apply(self,data):
        result=list(data)
        for idx in self.cleared:
            if idx<len(result): result[idx]=0
        return result
