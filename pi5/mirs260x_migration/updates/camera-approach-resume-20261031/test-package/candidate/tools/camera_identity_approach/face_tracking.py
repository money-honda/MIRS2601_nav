"""Selected-face ROI and coarse horizontal ranging envelope; no identity shortcut."""
import math

def search_roi(face,width,height):
    x,y,w,h=face
    if not all(math.isfinite(v) for v in face) or min(w,h)<=0:raise ValueError('Invalid tracked face')
    cx,cy=x+w/2,y+h/2
    # A bounded search area around the previous confirmed face, with room to move.
    side=max(128.,2.4*max(w,h))
    x0=max(0,math.floor(cx-side/2));y0=max(0,math.floor(cy-side/2))
    x1=min(width,math.ceil(cx+side/2));y1=min(height,math.ceil(cy+side/2))
    if x1-x0<64 or y1-y0<64:raise ValueError('Tracked face outside image')
    return x0,y0,x1,y1

def range_box(face,width,height):
    """Approximate person envelope. Only its horizontal extent is used for LiDAR."""
    x,y,w,h=face;cx=x+w/2
    return [max(0,int(cx-1.6*w)),max(0,int(y-.5*h)),
            min(width,int(math.ceil(cx+1.6*w))),min(height,int(math.ceil(y+5*h)))]
