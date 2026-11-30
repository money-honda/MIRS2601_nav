from pathlib import Path
import hashlib
import importlib.util
import json
import shutil
import difflib

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('recognition_config', HERE/'recognition_settings.py')
module = importlib.util.module_from_spec(spec)
import sys
sys.modules[spec.name] = module
spec.loader.exec_module(module)
candidate = HERE/'candidate'
camera = candidate/'tools/camera_identity_approach'
camera.mkdir(parents=True, exist_ok=True)
shutil.copyfile(HERE/'recognition_settings.py', camera/'recognition_settings.py')
module.save_settings(module.RecognitionSettings(**module.RELAXED), camera/'recognition_settings.json')
changes = {
 'tools/camera_identity_approach/identity.py': [
  ('import numpy as np', 'import numpy as np\nfrom recognition_settings import SETTINGS'),
  ('def __init__(self,threshold=.45,margin=.08,enroll_hits=3,confirm_hits=2):',
   'def __init__(self,threshold=None,margin=None,enroll_hits=None,confirm_hits=None):\n        threshold=SETTINGS.face_match_threshold if threshold is None else threshold\n        margin=SETTINGS.face_match_margin if margin is None else margin\n        enroll_hits=SETTINGS.enroll_hits if enroll_hits is None else enroll_hits\n        confirm_hits=SETTINGS.confirm_hits if confirm_hits is None else confirm_hits'),
  ("choices[0][0]>=.65", "choices[0][0]>=SETTINGS.enrollment_similarity")],
 'tools/camera_identity_approach/face_identity.py': [
  ('from identity import unit', 'from identity import unit\nfrom recognition_settings import SETTINGS'),
  ('np.linalg.norm(eyes[1]-eyes[0])<12', 'np.linalg.norm(eyes[1]-eyes[0])<SETTINGS.min_eye_distance_px'),
  ('min(hi-lo)<32', 'min(hi-lo)<SETTINGS.min_face_px'),
  ('abs(head_yaw)>35', 'abs(head_yaw)>SETTINGS.face_yaw_deg'),
  ('35<=brightness<=235', 'SETTINGS.brightness_min<=brightness<=SETTINGS.brightness_max'),
  ('sharpness<25', 'sharpness<SETTINGS.sharpness_min')],
 'tools/camera_identity_approach/detector.py': [
  ('from face_tracking import search_roi,range_box', 'from face_tracking import search_roi,range_box\nfrom recognition_settings import SETTINGS'),
  ('self.vis_min=.5', 'self.vis_min=SETTINGS.pose_min_visibility'),
  ('num_poses=supplied.MAX_PERSONS', 'num_poses=SETTINGS.max_people'),
  ('self.vis_min,60,1,1', 'self.vis_min,SETTINGS.min_face_roi_px,1,1'),
  ('height,self.vis_min,60)', 'height,self.vis_min,SETTINGS.min_face_roi_px)')],
 'tools/camera_approach/visual_range.py': [
  ('import statistics', 'import statistics\nfrom camera_identity_approach.recognition_settings import SETTINGS'),
  ('abs(camera.yaw-yaw)>20 or abs(camera.pitch-pitch)>25', 'abs(camera.yaw-yaw)>SETTINGS.approach_yaw_deg or abs(camera.pitch-pitch)>SETTINGS.approach_pitch_deg'),
  ('min(w,h)<32', 'min(w,h)<SETTINGS.min_face_px'),
  ('abs(error)>.25', 'abs(error)>SETTINGS.reference_center_error'),
  ('len(self.samples)<5 or self.samples[-1][0]-self.samples[0][0]<1.', 'len(self.samples)<SETTINGS.reference_hits or self.samples[-1][0]-self.samples[0][0]<SETTINGS.reference_span_s'),
  ('max(widths)/min(widths)>1.15', 'max(widths)/min(widths)>SETTINGS.reference_width_ratio')]
}
manifest={'before':{},'candidate':{}};patch=[]
for name,replacements in changes.items():
 old=(HERE/'current'/name).read_bytes(); before=old.decode('utf-8'); after=before
 for source,target in replacements:
  if source not in after: raise RuntimeError('Missing source: '+name+' '+source)
  after=after.replace(source,target)
 compile(after,name,'exec')
 path=candidate/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(after,encoding='utf-8',newline='\n')
 manifest['before'][name]=hashlib.sha256(old).hexdigest()
 patch.extend(difflib.unified_diff(before.splitlines(True),after.splitlines(True),fromfile=name+'.before',tofile=name))
for p in candidate.rglob('*'):
 if p.is_file():manifest['candidate'][p.relative_to(candidate).as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
(HERE/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
(HERE/'changes.patch').write_text(''.join(patch),encoding='utf-8')
print('Prepared',len(manifest['candidate']),'files')
