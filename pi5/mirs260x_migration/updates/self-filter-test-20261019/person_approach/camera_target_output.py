"""Small integration API for a teammate's selected-person detector.

Only ID, face box, angles and validity leave the detector; no face embeddings.
"""
import json
import os
from pathlib import Path
import time
import uuid
from person_target import CameraTarget


class TargetOutput:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.source = str(uuid.uuid4())
        self.seq = 0

    def write(self, *, stamp, identity_stamp, person_id, bbox, image_width, image_height,
              head_yaw_deg=0., head_pitch_deg=0., detected=False, identity_confirmed=False,
              frame_id='camera_front_optical'):
        self.seq += 1
        packet = dict(version=1, source=self.source, seq=self.seq, stamp=stamp,
                      identity_stamp=identity_stamp, person_id=person_id, bbox=bbox,
                      image_width=image_width, image_height=image_height, head_yaw_deg=head_yaw_deg,
                      head_pitch_deg=head_pitch_deg, detected=detected,
                      identity_confirmed=identity_confirmed, frame_id=frame_id)
        CameraTarget.parse(packet)
        temporary = self.path.with_name(self.path.name+'.'+self.source+'.tmp')
        temporary.write_text(json.dumps(packet, allow_nan=False), encoding='utf-8')
        os.replace(temporary, self.path)
        return packet

    def lost(self, width=640, height=480):
        return self.write(stamp=time.time(), identity_stamp=0., person_id=None, bbox=None,
                          image_width=width, image_height=height)
