"""Preview adapter for the unchanged, user-provided person_detect.py.

Calls its detect() directly. No ROS publishers, motor interface, image recording,
identity embedding, or second person-detector model is used.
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


class PoseTap:
    def __init__(self,model):
        self.model=model
        self.result=None

    def detect_for_video(self,image,timestamp):
        self.result=self.model.detect_for_video(image,timestamp)
        return self.result


class PersonDetector:
    def __init__(self):
        # Same models, maximum people, and thresholds as the supplied node.
        cv2.setNumThreads(2)
        self.hfov=70.0
        self.vis_min=.5
        self.last_ts=0
        self.pose_model=vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=supplied.ensure_model(supplied.POSE_URL)),
            running_mode=vision.RunningMode.VIDEO,num_poses=supplied.MAX_PERSONS))
        self.pose=PoseTap(self.pose_model)
        self.face=vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=supplied.ensure_model(supplied.FACE_URL)),
            running_mode=vision.RunningMode.IMAGE,num_faces=1,
            output_facial_transformation_matrixes=True))

    def detect(self,frame):
        rgb=np.ascontiguousarray(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
        self.last_ts=max(int(time.monotonic()*1000),self.last_ts+1)
        detected=supplied.detect(rgb,self.pose,self.face,self.last_ts,self.hfov,self.vis_min,60,1,1)
        height,width=frame.shape[:2]
        boxes=[]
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
            boxes.append((ray[0],[int(lo[0]),int(lo[1]),int(hi[0]),int(hi[1])]))
        boxes.sort(key=lambda item:item[0])
        people=[]
        for person,(_,box) in zip(detected,boxes):
            bearing,elevation=supplied.ray_angles(person['ray'])
            yaw=person['yaw'];head=person['head']
            values=[bearing,elevation,yaw]+([head['yaw']] if head else [])
            if not all(math.isfinite(v) for v in values):continue
            direction=supplied.yaw_label(yaw)
            label=f"{direction} {yaw:+.0f} deg"+(f" / head {head['yaw']:+.0f}" if head else '')
            people.append(dict(bbox_xyxy=box,label=label,centre_x=(box[0]+box[2])/(2*width),
                               centre_y=(box[1]+box[3])/(2*height),bearing_deg=round(bearing,1),
                               elevation_deg=round(elevation,1),body_yaw_deg=round(yaw,1),
                               body_direction=direction,head_yaw_deg=round(head['yaw'],1) if head else None))
        return people

    def close(self):
        self.pose_model.close()
        self.face.close()
