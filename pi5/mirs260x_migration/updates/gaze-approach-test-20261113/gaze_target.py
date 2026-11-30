"""Acquire one fresh head-facing observation, without personal identity."""
import math,json
from pathlib import Path
SETTINGS=json.loads((Path(__file__).resolve().parent/"gaze_settings.json").read_text())
from types import SimpleNamespace

def reference_range(target,config,camera_distance):
    u=target.bbox[0]+target.bbox[2]/2
    ray=math.atan2(config.cx_px-u,config.fx_px)+math.radians(config.camera_yaw_deg)
    return math.hypot(config.camera_x_m+camera_distance*math.cos(ray),
                      config.camera_y_m+camera_distance*math.sin(ray))

def target_from_status(status,now,config):
    if status.get('fresh') is not True:raise ValueError('新しいカメラ画像を待っています')
    stamp=status.get('capture_stamp');session=status.get('session_id')
    if type(stamp) not in (int,float) or not math.isfinite(stamp) or not -.1<=now-stamp<=SETTINGS["max_capture_age_s"]:
        raise ValueError('新しい顔向き判定を待っています')
    if not isinstance(session,str) or not 1<=len(session)<=40:raise ValueError('カメラ接続を確認してください')
    if status.get('face_detected') is not True or status.get('facing_robot') is not True:
        raise ValueError('一度カメラの方を向いてください')
    yaw,pitch=status.get('yaw_deg'),status.get('pitch_deg')
    if not all(type(x) in (int,float) and math.isfinite(x) for x in (yaw,pitch)) or abs(yaw)>SETTINGS["max_yaw_deg"] or abs(pitch)>SETTINGS["max_pitch_deg"]:
        raise ValueError('顔の向きの確認待ち')
    w,h=status.get('native_width'),status.get('native_height');box=status.get('head_box')
    if type(w) is not int or type(h) is not int or min(w,h)<=0 or max(w,h)>8192:raise ValueError('画像サイズが無効です')
    if abs(w/h-config.image_width/config.image_height)>.01:raise ValueError('カメラの縦横比と距離設定が一致しません')
    if not isinstance(box,list) or len(box)!=4 or not all(type(x) in (int,float) and math.isfinite(x) for x in box):raise ValueError('頭部の枠が無効です')
    x0,y0,x1,y1=box
    if not (0<=x0<x1<=w and 0<=y0<y1<=h):raise ValueError('頭部の枠が範囲外です')
    # Normalize the image coordinates to the existing provisional intrinsics.
    x0,x1=x0*config.image_width/w,x1*config.image_width/w
    y0,y1=y0*config.image_height/h,y1*config.image_height/h
    return SimpleNamespace(source='gaze-test:'+session,person_id='GAZE_TEST',stamp=stamp,
                           bbox=(x0,y0,x1-x0,y1-y0),body_box=[x0,y0,x1,y1])
