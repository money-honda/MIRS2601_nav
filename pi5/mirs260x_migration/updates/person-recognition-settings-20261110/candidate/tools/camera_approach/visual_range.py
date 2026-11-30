"""Same-session relative face-size ranging, explicitly approximate; no leg classifier."""
import math
import statistics
from camera_identity_approach.recognition_settings import SETTINGS


class VisualTarget:
    def __init__(self,config,reference_distance=1.5,stop_distance=1.25):
        if not all(type(v) in (int,float) and math.isfinite(v) for v in (reference_distance,stop_distance)):
            raise ValueError('Reference/stop distances must be finite numbers')
        if not 1.3<=reference_distance<=3 or not 1.0<=stop_distance<reference_distance:
            raise ValueError('Invalid measured reference/stop distances')
        self.config=config;self.reference_distance=reference_distance;self.stop_distance=stop_distance
        self.source=self.person_id=None;self.samples=[];self.reference_width=None;self.last_seq=None
        self.reference_yaw=self.reference_pitch=None

    def check(self,camera,now):
        camera.valid(now,self.config)
        if self.source is not None and (camera.source,camera.person_id)!=(self.source,self.person_id):
            raise ValueError('Selected person or camera session changed')
        if self.last_seq is not None and camera.seq<self.last_seq:raise ValueError('Camera replay')
        yaw=self.reference_yaw or 0.;pitch=self.reference_pitch or 0.
        if abs(camera.yaw-yaw)>SETTINGS.approach_yaw_deg or abs(camera.pitch-pitch)>SETTINGS.approach_pitch_deg:
            raise ValueError('Face is not directed toward the camera')
        x,y,w,h=camera.bbox
        if min(w,h)<SETTINGS.min_face_px:raise ValueError('Face is too small for approach')
        error=(x+w/2-self.config.image_width/2)/(self.config.image_width/2)
        if abs(error)>.65:raise ValueError('Selected face is outside the approach field')
        return w,error

    def reference(self,camera,now):
        width,error=self.check(camera,now)
        if self.source is None:self.source,self.person_id=camera.source,camera.person_id
        if abs(error)>SETTINGS.reference_center_error:raise ValueError('Stand near the centre of the camera for the reference')
        if camera.seq!=self.last_seq:
            self.samples.append((camera.stamp,width,camera.yaw,camera.pitch));self.last_seq=camera.seq
        if len(self.samples)<SETTINGS.reference_hits or self.samples[-1][0]-self.samples[0][0]<SETTINGS.reference_span_s:return False
        widths=[s[1] for s in self.samples]
        if max(widths)/min(widths)>SETTINGS.reference_width_ratio:raise ValueError('Face size changed while measuring the reference')
        self.reference_width=statistics.median(widths)
        self.reference_yaw=statistics.median(s[2] for s in self.samples)
        self.reference_pitch=statistics.median(s[3] for s in self.samples)
        return True

    def command(self,camera,now):
        width,error=self.check(camera,now)
        if self.reference_width is None:raise ValueError('No face-size reference')
        self.last_seq=camera.seq
        # The user measures distance from the LiDAR centre; lens is 25 cm ahead.
        lens_forward=self.config.camera_x_m-.005
        distance=lens_forward+(self.reference_distance-lens_forward)*self.reference_width/width
        if not math.isfinite(distance) or not .35<=distance<=5:raise ValueError('Implausible visual range')
        if distance<=self.stop_distance:return 0.,0.,distance,True
        angular=max(-.20,min(.20,-.8*error))
        linear=.10 if abs(error)<=.06 else 0.
        return linear,angular,distance,False
