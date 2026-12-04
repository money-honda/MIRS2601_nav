"""Stationary, no-identity head detail viewer. No ROS or motor interface.

Frames and crops stay in RAM. No photographs, embeddings, or recording files.
"""
import argparse,ctypes,json,math,resource,threading,time,uuid
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlsplit
import cv2,numpy as np,mediapipe as mp
from mediapipe.tasks.python import BaseOptions,vision
from crop_geometry import around,head_box
from stream_delivery import LatestFrames,stream

ROOT=Path('/home/mirs2601/mirs260x_migration')
HERE=Path(__file__).resolve().parent
GAZE_SETTINGS=json.loads((ROOT/'updates/gaze-approach-test-20261113/gaze_settings.json').read_text())
lock=threading.Lock();stop=threading.Event()
store={'at':0.,'full':None,'head':None,'status':{'state':'starting','motion_enabled':False}}
selection=None
frames=LatestFrames()

def jpeg(frame,width,quality):
    h,w=frame.shape[:2]
    shown=cv2.resize(frame,(width,max(1,round(h*width/w))),interpolation=cv2.INTER_LINEAR if width>w else cv2.INTER_AREA)
    ok,data=cv2.imencode('.jpg',shown,[cv2.IMWRITE_JPEG_QUALITY,quality])
    if not ok:raise ValueError('JPEG encoding failed')
    return data.tobytes()

def run(args):
    camera=pose=face=None
    session_id=uuid.uuid4().hex
    try:
        assets=ROOT/'tools/camera_identity_approach/assets'
        pose_path=assets/'pose_landmarker_lite.task';face_path=assets/'face_landmarker.task'
        for p in (pose_path,face_path):
            if not p.exists():raise RuntimeError('モデルが見つかりません: '+str(p))
        pose=vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(pose_path)),running_mode=vision.RunningMode.VIDEO,num_poses=1))
        face=vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(face_path)),running_mode=vision.RunningMode.IMAGE,
            num_faces=1,output_facial_transformation_matrixes=True))
        devices=list(Path('/dev/v4l/by-id').glob('*-video-index0'))
        if not devices:raise RuntimeError('USBカメラが見つかりません')
        camera=cv2.VideoCapture(str(devices[0]),cv2.CAP_V4L2)
        camera.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH,args.width);camera.set(cv2.CAP_PROP_FRAME_HEIGHT,args.height)
        camera.set(cv2.CAP_PROP_FPS,10);camera.set(cv2.CAP_PROP_BUFFERSIZE,1)
        if not camera.isOpened():raise RuntimeError('カメラを開けません')
        timestamp=0;previous_completed=None;processing_fps=None;next_analysis_at=0.
        blank=np.zeros((360,640,3),dtype=np.uint8)
        cv2.putText(blank,'Head not detected',(50,180),cv2.FONT_HERSHEY_SIMPLEX,1,(190,190,190),2)
        no_head=jpeg(blank,640,80)
        while not stop.is_set():
            if not camera.grab():raise RuntimeError('カメラ映像が途切れました')
            capture_stamp=time.time()
            # Drain compressed captures, but decode only the selected latest frame.
            if time.monotonic()<next_analysis_at:continue
            began=time.monotonic();next_analysis_at=began+1/args.max_fps
            ok,frame=camera.retrieve()
            if not ok or frame is None:raise RuntimeError('カメラ映像が途切れました')
            h,w=frame.shape[:2]
            with lock:chosen=selection
            if chosen is not None:
                box=around(*chosen[:2],w,h,chosen[2]);mode='manual'
            else:
                # Find the person on a smaller copy; crop from the native frame.
                scale=min(1.,1280/w);small=cv2.resize(frame,(round(w*scale),round(h*scale)))
                timestamp=max(timestamp+1,int(time.monotonic()*1000))
                result=pose.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB,data=cv2.cvtColor(small,cv2.COLOR_BGR2RGB)),timestamp)
                box=head_box(result.pose_landmarks[0],w,h) if result.pose_landmarks else None;mode='auto'
            info=dict(state='live',motion_enabled=False,identity_recognition=False,recording=False,
                      session_id=session_id,capture_stamp=capture_stamp,
                      native_width=w,native_height=h,requested_width=args.width,requested_height=args.height,
                      selection_mode=mode,head_box=box,face_detected=False,facing_robot=None,yaw_deg=None,pitch_deg=None)
            head=None
            if box:
                x0,y0,x1,y1=box;crop=frame[y0:y1,x0:x1].copy()
                result=face.detect(mp.Image(image_format=mp.ImageFormat.SRGB,data=cv2.cvtColor(crop,cv2.COLOR_BGR2RGB)))
                info.update(crop_width=x1-x0,crop_height=y1-y0)
                if result.facial_transformation_matrixes:
                    m=result.facial_transformation_matrixes[0]
                    yaw=math.degrees(math.atan2(float(m[0][2]),float(m[2][2])))
                    pitch=math.degrees(math.atan2(-float(m[1][2]),math.hypot(float(m[0][2]),float(m[2][2]))))
                    if math.isfinite(yaw) and math.isfinite(pitch):
                        info.update(face_detected=True,yaw_deg=round(yaw,1),pitch_deg=round(pitch,1),
                                    facing_robot=abs(yaw)<=GAZE_SETTINGS["max_yaw_deg"] and abs(pitch)<=GAZE_SETTINGS["max_pitch_deg"])
                head=jpeg(crop,640,95)
                cv2.rectangle(frame,(x0,y0),(x1,y1),(0,220,255),max(2,w//500))
            full=jpeg(frame,800,80);completed=time.monotonic()
            info['processing_ms']=round((completed-began)*1000)
            if previous_completed is not None:
                instant=1/max(.001,completed-previous_completed)
                processing_fps=instant if processing_fps is None else .2*instant+.8*processing_fps
            previous_completed=completed
            info.update(processing_fps=round(processing_fps,1) if processing_fps else None,delivery='latest_frame_mjpeg',
                        max_analysis_fps=args.max_fps,analysis_seq=frames.seq+1)
            with lock:store.update(at=time.monotonic(),full=full,head=head,status=info)
            frames.publish(full,head if head is not None else no_head)
    except Exception as error:
        with lock:store.update(at=0.,full=None,head=None,status=dict(state='error',message=str(error),motion_enabled=False))
        print('PREVIEW_ERROR',repr(error),flush=True)
    finally:
        if camera is not None:camera.release()
        if pose is not None:pose.close()
        if face is not None:face.close()

class Handler(BaseHTTPRequestHandler):
    def allowed(self):return urlsplit('http://'+self.headers.get('Host','')).hostname in ('127.0.0.1','localhost','::1')
    def do_GET(self):
        if not self.allowed():self.send_error(403);return
        path=urlsplit(self.path).path
        if path in ('/stream/full','/stream/head'):
            stream(self,frames,path.rsplit('/',1)[-1],stop);return
        with lock:
            age=time.monotonic()-store['at'];fresh=store['at']>0 and age<2
            status=dict(store['status'],fresh=fresh,frame_age_s=round(age,3) if store['at'] else None)
            full=store['full'] if fresh else None;head=store['head'] if fresh else None
        if path=='/':body=(HERE/'index.html').read_bytes();mime='text/html; charset=utf-8'
        elif path=='/status':body=json.dumps(status,ensure_ascii=False,allow_nan=False).encode();mime='application/json'
        elif path in ('/frame.jpg','/head.jpg'):
            body=full if path=='/frame.jpg' else head;mime='image/jpeg'
            if body is None:self.send_error(503);return
        else:self.send_error(404);return
        self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store');self.end_headers()
        try:self.wfile.write(body)
        except (BrokenPipeError,ConnectionResetError):pass
    def do_POST(self):
        global selection
        if not self.allowed() or self.headers.get('Origin')!='http://'+self.headers.get('Host',''):self.send_error(403);return
        try:
            if self.path!='/select':raise ValueError('Invalid endpoint')
            length=int(self.headers.get('Content-Length','0'))
            if not 0<length<1024:raise ValueError('Invalid body')
            data=json.loads(self.rfile.read(length))
            if data.get('mode')=='auto':value=None
            else:
                value=(data['u'],data['v'],data['fraction']);around(*value[:2],1920,1080,value[2])
            with lock:selection=value
            self.send_response(204);self.end_headers()
        except (ValueError,KeyError,TypeError):self.send_error(400)
    def log_message(self,*args):pass

def main():
    resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    if ctypes.CDLL(None,use_errno=True).prctl(4,0,0,0,0)!=0:raise RuntimeError('Cannot disable core dumps')
    parser=argparse.ArgumentParser();parser.add_argument('--width',type=int,default=1920);parser.add_argument('--height',type=int,default=1080)
    parser.add_argument('--max-fps',type=float,default=5.)
    args=parser.parse_args()
    if not math.isfinite(args.max_fps) or not .5<=args.max_fps<=10:parser.error('max-fps must be between 0.5 and 10')
    if (args.width,args.height) not in [(1280,720),(1920,1080),(3840,2160)]:parser.error('Unsupported size')
    server=ThreadingHTTPServer(('127.0.0.1',8772),Handler)
    def reconnecting_camera():
        while not stop.is_set():
            run(args)
            if stop.wait(2):break
    worker=threading.Thread(target=reconnecting_camera,daemon=True);worker.start()
    print('HEAD_DETAIL_PREVIEW http://127.0.0.1:8772/ motion disabled',flush=True)
    try:server.serve_forever(.2)
    except KeyboardInterrupt:pass
    finally:stop.set();server.server_close();worker.join(10)

if __name__=='__main__':main()
