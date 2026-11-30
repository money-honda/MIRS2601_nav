"""Limit inference work near a selected person; identity is still checked afresh."""
import math


def region(box,width):
    left,_,right,_=box
    margin=max(80.,(right-left)*.35)
    lo=max(0,int(left-margin));hi=min(width,int(math.ceil(right+margin)))
    return (lo,hi) if hi-lo>=160 else (0,width)


def restore(people,x0,width,height,hfov=70.):
    for person in people:
        box=list(person['bbox_xyxy']);box[0]+=x0;box[2]+=x0
        person['bbox_xyxy']=box
        if person.get('face_bbox_xywh') is not None:
            face=list(person['face_bbox_xywh']);face[0]+=x0;person['face_bbox_xywh']=face
        person['source_width']=width;person['source_height']=height
        person['centre_x']=(box[0]+box[2])/(2*width)
        person['centre_y']=(box[1]+box[3])/(2*height)
        person['bearing_deg']=round(math.degrees(math.atan((person['centre_x']-.5)*2*math.tan(math.radians(hfov/2)))),1)
    return people
