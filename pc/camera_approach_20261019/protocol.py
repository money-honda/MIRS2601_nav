"""Convert only the selected, freshly identified face. No images or embeddings."""
import math


def packet_from_status(status, source, seq, now):
    session=status.get('session_id')
    if not isinstance(session,str) or not 1<=len(session)<=40:
        raise ValueError('Camera session is missing')
    stamp=status.get('detection_stamp')
    if type(stamp) not in (int,float) or not math.isfinite(stamp):
        raise ValueError('Capture time is missing')
    selected=status.get('identity',{}).get('selected_id')
    people=[p for p in status.get('people',[]) if p.get('person_id')==selected and p.get('identity_state')=='confirmed'] if selected else []
    valid=(status.get('fresh') is True and status.get('detection_fresh') is True
           and -.1<=now-stamp<=.5 and len(people)==1)
    person=people[0] if valid else {}
    box=person.get('face_bbox_xywh')
    width,height=person.get('source_width',640),person.get('source_height',480)
    yaw,pitch=person.get('head_yaw_deg'),person.get('head_pitch_deg')
    if valid:
        valid=(type(width) is int and type(height) is int and
               isinstance(box,list) and len(box)==4 and
               all(type(v) in (int,float) and math.isfinite(v) for v in box+[yaw,pitch]))
        if valid:
            x,y,w,h=box
            valid=min(x,y)>=0 and min(w,h)>0 and x+w<=width and y+h<=height
    body=person.get('bbox_xyxy') if valid else None
    return dict(version=1,source=source+':'+session,seq=seq,stamp=stamp,identity_stamp=stamp,
                detected=bool(valid),identity_confirmed=bool(valid),person_id=selected,
                bbox=box if valid else None,body_bbox_xyxy=body,head_yaw_deg=yaw if valid else 0.,
                head_pitch_deg=pitch if valid else 0.,image_width=width,image_height=height,
                frame_id='camera_front_optical')
