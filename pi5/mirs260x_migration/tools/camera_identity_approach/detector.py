"""Preview adapter for the unchanged, user-provided person_detect.py.

Calls its detect() directly. No ROS publishers, motor interface, image recording,
image recording is used. Face features remain inside the session in RAM.
"""
import math
import os
from pathlib import Path
import time
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
os.environ.setdefault('MIRS_MODEL_DIR',str(ROOT/'assets'))
import person_detect as supplied
from mediapipe.tasks.python import BaseOptions, vision
from face_identity import FaceFeatures, face_row
from identity import IdentitySession
from tracking_crop import region,restore
from face_tracking import search_roi,range_box
from recognition_settings import SETTINGS
import timing  # field measurement: [計測] line

# ponytail: face ID (SFace) runs on every n-th tracked frame; between them the last confirmed result is reused.
# Ceiling: an identity change is seen up to n frames late. Raise n if the Pi 5 CPU is still short.
FACE_ID_EVERY = 2


class PoseTap:
    def __init__(self,model):
        self.model=model
        self.result=None

    def detect_for_video(self,image,timestamp):
        self.result=self.model.detect_for_video(image,timestamp)
        return self.result


class FaceTap:
    def __init__(self,model):
        self.model=model
        self.records=[]
        self.matrices=[]

    def detect(self,image):
        result=self.model.detect(image)
        self.records.append(result.face_landmarks[0] if result.face_landmarks else None)
        self.matrices.append(result.facial_transformation_matrixes[0] if result.facial_transformation_matrixes else None)
        return result

    def close(self):self.model.close()


class PersonDetector:
    def __init__(self,identity=None):
        # Same models, maximum people, and thresholds as the supplied node.
        cv2.setNumThreads(2)
        self.hfov=70.0
        self.vis_min=SETTINGS.pose_min_visibility
        self.last_ts=0
        self.pose_model=vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=supplied.ensure_model(supplied.POSE_URL)),
            running_mode=vision.RunningMode.VIDEO,num_poses=SETTINGS.max_people))
        self.pose=PoseTap(self.pose_model)
        face=vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=supplied.ensure_model(supplied.FACE_URL)),
            running_mode=vision.RunningMode.IMAGE,num_faces=1,
            output_facial_transformation_matrixes=True))
        self.face=FaceTap(face)
        self.features=FaceFeatures()
        self.identity=identity or IdentitySession()
        self.last_boxes={}
        self.fast_selected=os.environ.get('MIRS_SELECTED_FACE_TRACKING','0')=='1'
        self.last_face=None
        self.face_turn=0
        self.last_identity=None  # (time, person_id, identity) of the last confirmed SFace result

    def detect(self,frame):
        height,width=frame.shape[:2]
        selected=self.identity.public([],False)['selected_id']
        if (self.fast_selected and selected and self.last_face is not None
                and self.last_face[0]==selected and time.monotonic()-self.last_face[2]<.5):
            people=self.detect_selected_face(frame,selected,self.last_face[1])
            # A miss or mismatched ID is not replaced by another person in this
            # frame. Publish loss, then do a full-image search on the next frame.
            self.last_face=None
            if people:self.remember_face(people)
            return people
        previous=self.last_boxes.get(selected)
        x0,x1=region(previous[0],width) if previous and time.monotonic()-previous[1]<.5 else (0,width)
        people=restore(self.detect_frame(frame[:,x0:x1]),x0,width,height,self.hfov)
        # The crop chooses where to spend compute, never which ID to assign.
        # Any missing/mismatched face returns to a full-image search next frame.
        self.last_boxes={p['person_id']:(p['bbox_xyxy'],time.monotonic()) for p in people
                         if p.get('identity_state')=='confirmed' and p.get('person_id')}
        self.remember_face(people)
        return people

    def remember_face(self,people):
        selected=self.identity.public([],False)['selected_id']
        matching=[p for p in people if p.get('person_id')==selected and p.get('identity_state')=='confirmed'
                  and p.get('face_bbox_xywh') is not None]
        self.last_face=(selected,matching[0]['face_bbox_xywh'],time.monotonic()) if len(matching)==1 else None

    def detect_selected_face(self,frame,selected,previous):
        height,width=frame.shape[:2];roi=supplied.square_box(*search_roi(previous,width,height),width,height)  # square: see square_box
        x0,y0,x1,y1=roi
        t=time.monotonic()
        rgb=np.ascontiguousarray(cv2.cvtColor(frame[y0:y1,x0:x1],cv2.COLOR_BGR2RGB))
        t=timing.lap('選択顔:色変換',t)
        self.face.records=[];self.face.matrices=[]
        result=self.face.detect(supplied.mp.Image(image_format=supplied.mp.ImageFormat.SRGB,data=rgb))
        t=timing.lap('選択顔:顔推論',t)
        if not result.face_landmarks or not result.facial_transformation_matrixes:return []
        landmarks=result.face_landmarks[0];matrix=result.facial_transformation_matrixes[0]
        yaw=supplied.head_yaw(matrix)
        pitch=math.degrees(math.atan2(-float(matrix[1][2]),math.hypot(float(matrix[0][2]),float(matrix[2][2]))))
        if not all(math.isfinite(v) for v in (yaw,pitch)):return []
        face=face_row(landmarks,roi,frame.shape)
        self.face_turn+=1
        now=time.monotonic();last=self.last_identity
        if (self.face_turn%FACE_ID_EVERY and last is not None and last[1]==selected and now-last[0]<=1.
                and face is not None and abs(yaw)<=SETTINGS.face_yaw_deg):
            identity=last[2]  # thinned: the face position above is still per frame
            timing.hit('選択顔:識別を再利用')
        else:
            timing.hit('選択顔:識別を実行')
            vector=self.features.extract(frame,landmarks,roi,yaw)
            identity=self.identity.update([vector])[0]
            confirmed=identity.get('identity_state')=='confirmed' and identity.get('person_id')==selected
            self.last_identity=(now,selected,identity) if confirmed else None
        if (face is None or identity.get('identity_state')!='confirmed'
                or identity.get('person_id')!=selected):return []
        box=range_box(face[:4],width,height);ray=supplied.pixel_to_ray(face[0]+face[2]/2,face[1]+face[3]/2,width,height,self.hfov)
        bearing,elevation=supplied.ray_angles(ray)
        person=dict(bbox_xyxy=box,label=f'{selected} / head {yaw:+.0f}',
                    centre_x=float(face[0]+face[2]/2)/width,centre_y=float(face[1]+face[3]/2)/height,
                    bearing_deg=bearing,elevation_deg=elevation,body_yaw_deg=None,body_direction='unknown',
                    head_yaw_deg=yaw,head_pitch_deg=pitch,face_bbox_xywh=[float(v) for v in face[:4]],
                    source_width=width,source_height=height,face_quality=dict(self.features.quality),
                    range_box_source='current_confirmed_face_envelope')
        person.update(identity)
        timing.lap('選択顔:特徴・識別', t)
        return [person]

    def detect_frame(self,frame):
        t=time.monotonic()
        rgb=np.ascontiguousarray(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
        t=timing.lap('全体:色変換',t)
        self.last_ts=max(int(time.monotonic()*1000),self.last_ts+1)
        self.face.records=[]
        self.face.matrices=[]
        detected=supplied.detect(rgb,self.pose,self.face,self.last_ts,self.hfov,self.vis_min,SETTINGS.min_face_roi_px,1,1)
        t=timing.lap('全体:姿勢・顔推論',t)
        height,width=frame.shape[:2]
        boxes=[];face_index=0
        for norm,world in zip(self.pose.result.pose_landmarks,self.pose.result.pose_world_landmarks):
            vis=np.array([p.visibility for p in norm])
            uv=np.array([[p.x*width,p.y*height] for p in norm])
            wld=np.array([[p.x,p.y,p.z] for p in world])
            if supplied.body_yaw(vis,wld,self.vis_min) is None:
                continue
            torso=[i for i in (11,12,23,24) if vis[i]>=self.vis_min]
            ray=supplied.pixel_to_ray(*uv[torso].mean(0),width,height,self.hfov)
            visible=uv[vis>=self.vis_min]
            lo=np.maximum(visible.min(0)-8,[0,0]);hi=np.minimum(visible.max(0)+8,[width,height])
            roi=supplied.head_roi(vis,uv,width,height,self.vis_min,SETTINGS.min_face_roi_px)
            landmarks=None;matrix=None
            if roi is not None:
                landmarks=self.face.records[face_index];matrix=self.face.matrices[face_index];face_index+=1
            boxes.append((ray[0],[int(lo[0]),int(lo[1]),int(hi[0]),int(hi[1])],roi,landmarks,matrix))
        boxes.sort(key=lambda item:item[0])
        people=[];vectors=[]
        for person,(_,box,roi,landmarks,matrix) in zip(detected,boxes):
            bearing,elevation=supplied.ray_angles(person['ray'])
            yaw=person['yaw'];head=person['head']
            values=[bearing,elevation,yaw]+([head['yaw']] if head else [])
            if not all(math.isfinite(v) for v in values):continue
            direction=supplied.yaw_label(yaw)
            label=f"{direction} {yaw:+.0f} deg"+(f" / head {head['yaw']:+.0f}" if head else '')
            face_box=face_row(landmarks,roi,frame.shape) if landmarks is not None and roi is not None else None
            pitch=math.degrees(math.atan2(-float(matrix[1][2]),math.hypot(float(matrix[0][2]),float(matrix[2][2])))) if matrix is not None else None
            people.append(dict(bbox_xyxy=box,label=label,centre_x=(box[0]+box[2])/(2*width),
                               centre_y=(box[1]+box[3])/(2*height),bearing_deg=round(bearing,1),
                               elevation_deg=round(elevation,1),body_yaw_deg=round(yaw,1),
                               body_direction=direction,head_yaw_deg=round(head['yaw'],1) if head else None,
                               head_pitch_deg=pitch if pitch is not None and math.isfinite(pitch) else None,
                               face_bbox_xywh=[float(v) for v in face_box[:4]] if face_box is not None else None,
                               source_width=width,source_height=height))
            vectors.append(self.features.extract(frame,landmarks,roi,head['yaw']) if head and roi else None)
            people[-1]['face_quality']=dict(self.features.quality) if head and roi else {'reason':'face_not_detected'}
        identities=self.identity.update(vectors)
        for person,identity in zip(people,identities):
            person.update(identity)
            person['label']=(identity['person_id'] or 'Face unconfirmed')+' / '+person['label']
        timing.lap('全体:特徴・識別', t)
        return people

    def close(self):
        self.pose_model.close()
        self.face.close()
