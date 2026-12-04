"""SFace features using existing MediaPipe face landmarks (no extra detector)."""
import hashlib
import json
import os
from pathlib import Path
import cv2
import numpy as np
from identity import unit
from recognition_settings import SETTINGS

ROOT=Path(__file__).resolve().parent


def face_row(landmarks,roi,shape):
    """Map MediaPipe landmarks to SFace's five-point image-coordinate layout."""
    if landmarks is None or len(landmarks)<468:return None
    x0,y0,x1,y1=roi
    points=np.array([[p.x*(x1-x0)+x0,p.y*(y1-y0)+y0] for p in landmarks],np.float32)
    eyes=sorted([points[[33,133]].mean(0),points[[362,263]].mean(0)],key=lambda p:p[0])
    mouth=sorted([points[61],points[291]],key=lambda p:p[0])
    key=np.array([eyes[0],eyes[1],points[1],mouth[0],mouth[1]],np.float32)
    height,width=shape[:2]
    if not np.all(np.isfinite(points)) or np.linalg.norm(eyes[1]-eyes[0])<SETTINGS.min_eye_distance_px:return None
    lo=points.min(0);hi=points.max(0)
    if min(hi-lo)<SETTINGS.min_face_px or np.any(lo<0) or hi[0]>=width or hi[1]>=height:return None
    return np.r_[lo,hi-lo,key.reshape(-1),1.].astype(np.float32)


class FaceFeatures:
    def __init__(self):
        profile=Path(os.environ.get('MIRS_SFACE_PROVENANCE',str(ROOT/'assets/sface-provenance.json')))
        provenance=json.loads(profile.read_text())
        model=profile.parent/provenance['filename']
        if hashlib.sha256(model.read_bytes()).hexdigest()!=provenance['sha256']:
            raise ValueError('SFace model checksum mismatch')
        self.model=cv2.FaceRecognizerSF_create(str(model),'')
        self.runtime=None
        backend=os.environ.get('MIRS_SFACE_BACKEND','opencv')
        if backend not in ('opencv','onnxruntime'):raise ValueError('Unsupported SFace backend')
        if backend=='onnxruntime':
            import onnxruntime as ort
            ort.disable_telemetry_events()
            options=ort.SessionOptions();options.log_severity_level=3
            options.intra_op_num_threads=1;options.inter_op_num_threads=1
            options.add_session_config_entry('session.intra_op.allow_spinning','0')
            options.add_session_config_entry('session.inter_op.allow_spinning','0')
            self.runtime=ort.InferenceSession(str(model),sess_options=options,providers=['CPUExecutionProvider'])
            inputs=self.runtime.get_inputs()
            if len(inputs)!=1 or inputs[0].shape!=[1,3,112,112] or inputs[0].type!='tensor(float)':
                raise ValueError('Unexpected SFace input contract')
            self.input_name=inputs[0].name

    def feature(self,face):
        if self.runtime is None:return self.model.feature(face).copy()
        # Same RGB, NCHW, unscaled input as OpenCV FaceRecognizerSF::feature.
        blob=cv2.dnn.blobFromImage(face,1.,(112,112),(0,0,0),True,False)
        value=self.runtime.run(None,{self.input_name:blob})[0]
        if value.shape!=(1,128) or not np.all(np.isfinite(value)):
            raise ValueError('Invalid SFace output')
        return value.copy()

    def extract(self,frame,landmarks,roi,head_yaw):
        self.quality={'reason':'head_not_facing'}
        if head_yaw is None or abs(head_yaw)>SETTINGS.face_yaw_deg:return None
        row=face_row(landmarks,roi,frame.shape)
        if row is None:
            self.quality={'reason':'face_geometry_or_resolution'};return None
        face=self.model.alignCrop(frame,row)
        gray=cv2.cvtColor(face,cv2.COLOR_BGR2GRAY)
        brightness=float(gray.mean());sharpness=float(cv2.Laplacian(gray,cv2.CV_32F).var())
        self.quality=dict(reason='accepted',brightness=round(brightness,1),sharpness=round(sharpness,1))
        if not SETTINGS.brightness_min<=brightness<=SETTINGS.brightness_max:
            self.quality['reason']='exposure';return None
        if sharpness<SETTINGS.sharpness_min:
            self.quality['reason']='blur';return None
        return unit(self.feature(face))
