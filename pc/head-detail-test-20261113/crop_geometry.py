"""Coordinates remain in the native camera image, not the web preview."""
import math

def around(u,v,width,height,fraction=.15):
    if not all(type(x) in (int,float) and math.isfinite(x) for x in (u,v,fraction)):
        raise ValueError('Invalid crop')
    if not 0<=u<=1 or not 0<=v<=1 or not .03<=fraction<=.4:raise ValueError('Crop outside image')
    side=max(16,round(width*fraction))
    x0=max(0,round(u*width-side/2));x1=min(width,round(u*width+side/2))
    y0=max(0,round(v*height-side/2));y1=min(height,round(v*height+side/2))
    return x0,y0,x1,y1

def head_box(landmarks,width,height):
    head=[p for p in landmarks[:11] if p.visibility>=.4 and 0<=p.x<=1 and 0<=p.y<=1]
    if len(head)<2:return None
    xs=[p.x for p in head];ys=[p.y for p in head]
    # Include chin and forehead around the visible nose/eyes/ears/mouth.
    extent=max(max(xs)-min(xs),(max(ys)-min(ys))*height/width,.025)*2.2
    return around((min(xs)+max(xs))/2,(min(ys)+max(ys))/2,width,height,min(.4,max(.03,extent)))
