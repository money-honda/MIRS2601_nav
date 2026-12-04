import sys,json,time,runpy
from pathlib import Path
root=Path('/home/mirs2601/mirs260x_migration');sys.path.insert(0,str(root/'tools/camera_identity_approach'))
import detector
detector.supplied.MAX_PERSONS=1
path=root/'updates/person-approach-trial-20261110/pose-diagnostic.json'
state={}
original=detector.supplied.body_yaw
def body(vis,wld,minimum):
 result=original(vis,wld,minimum)
 state.update(stamp=time.time(),visibility=[float(vis[i]) for i in (11,12,23,24)],body_yaw=result)
 path.write_text(json.dumps(state))
 return result
detector.supplied.body_yaw=body
old=detector.PoseTap.detect_for_video
def pose(self,image,stamp):
 result=old(self,image,stamp);state.update(stamp=time.time(),pose_count=len(result.pose_landmarks));path.write_text(json.dumps(state));return result
detector.PoseTap.detect_for_video=pose
sys.argv=[str(root/'tools/camera_identity_approach/preview.py'),'--width','1280','--height','720']
runpy.run_path(sys.argv[0],run_name='__main__')
