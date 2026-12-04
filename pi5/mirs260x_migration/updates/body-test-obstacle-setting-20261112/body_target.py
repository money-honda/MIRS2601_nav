"""Body-only test acquisition. Never claims face or personal identity."""
import math
from types import SimpleNamespace

def target_from_status(status,now,config):
    if status.get('fresh') is not True or status.get('detection_fresh') is not True:
        raise ValueError('新しい体の検出を待っています')
    stamp=status.get('detection_stamp');session=status.get('session_id')
    if type(stamp) not in (int,float) or not math.isfinite(stamp) or not -.1<=now-stamp<=.5:
        raise ValueError('体の検出データが古くなっています')
    if not isinstance(session,str) or not 1<=len(session)<=40:raise ValueError('カメラ接続を確認してください')
    people=status.get('people')
    if not isinstance(people,list) or not people:raise ValueError('体の検出待ち。体がカメラに映る位置に立ってください')
    if len(people)!=1:raise ValueError('複数人を検出しています。対象を1人にしてください')
    person=people[0];box=person.get('bbox_xyxy')
    if person.get('range_box_source')=='current_confirmed_face_envelope':raise ValueError('体の検出を待っています')
    if (person.get('source_width'),person.get('source_height'))!=(config.image_width,config.image_height):
        raise ValueError('カメラ画像と距離設定の大きさが一致しません')
    if not isinstance(box,list) or len(box)!=4 or not all(type(x) in (int,float) and math.isfinite(x) for x in box):
        raise ValueError('体の枠が無効です')
    x0,y0,x1,y1=box
    if not (0<=x0<x1<=config.image_width and 0<=y0<y1<=config.image_height):raise ValueError('体の枠が画像の範囲外です')
    # The label is a local trial label, never a recognized identity.
    return SimpleNamespace(source='body-test:'+session,person_id='BODY_TEST',stamp=stamp,
                           bbox=(x0,y0,x1-x0,y1-y0),body_box=box)
