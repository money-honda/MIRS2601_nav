"""Local USB-camera preview. No ROS nodes, motor interface, or image recording."""
import argparse
import json
import re
import struct
import threading
import time
import resource
import ctypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
import cv2
from detector import PersonDetector
from state import FrameStore
from pipeline import LatestDetection
import timing  # field measurement: [計測] line

ROOT = Path(__file__).resolve().parent


def usb_cameras():
    candidates = sorted(Path('/dev/v4l/by-id').glob('*-video-index0'))
    if candidates:
        return [str(p) for p in candidates]
    result = []
    for node in Path('/sys/class/video4linux').glob('video*'):
        if 'uvcvideo' in str((node/'device/driver').resolve()) and (node/'index').read_text().strip() == '0':
            result.append('/dev/'+node.name)
    return sorted(result)


def worker(store, stop, device=None, width=640, height=480):
    try:
        detector = PersonDetector(identity=store.identity)
    except Exception as error:
        store.unavailable('model_error', '検知モデルを読み込めません。起動ログを確認してください')
        print('MODEL_ERROR', repr(error), flush=True)
        return
    pipeline = LatestDetection()
    def inference_error(error):
        store.invalidate_detection();print('INFERENCE_ERROR',repr(error),flush=True)
    inference_thread = threading.Thread(target=pipeline.run, args=(detector,inference_error,store.publish_detection), daemon=True)
    inference_thread.start()
    try:
        capture_loop(store, stop, pipeline, device, width, height)
    finally:
        pipeline.close()
        inference_thread.join(2)
        if not inference_thread.is_alive():
            detector.close()


def capture_loop(store, stop, pipeline, device, width=640, height=480):
    while not stop.is_set():
        cameras = usb_cameras()
        selected = next((p for p in cameras if Path(p).resolve()==Path(device).resolve()),None) if device else (cameras[0] if cameras else None)
        if selected is None:
            store.unavailable('no_camera', 'カメラを接続してください')
            stop.wait(2)
            continue
        store.unavailable('connecting', 'カメラに接続しています', selected)
        capture = cv2.VideoCapture(selected, cv2.CAP_V4L2)
        try:
            if not capture.isOpened():
                raise RuntimeError('Cannot open camera')
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            capture.set(cv2.CAP_PROP_FPS, 15)
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            previous = None
            while not stop.is_set():
                read_started = time.monotonic()
                ok, frame = capture.read()
                timing.lap('カメラ読み取り待ち', read_started)
                captured, stamp = time.monotonic(), time.time()
                if not ok or frame is None or not frame.size:
                    raise RuntimeError('Camera frame unavailable')
                pipeline.submit(frame, captured, stamp)
                people, detection_age, inference_ms, detection_fps = pipeline.snapshot(captured)
                # Inference reads the original frame; annotate only a separate copy.
                draw_started = time.monotonic()
                source_height,source_width=frame.shape[:2]
                preview_height=round(480*source_height/source_width)
                frame = cv2.resize(frame, (480,preview_height), interpolation=cv2.INTER_AREA)
                people=[dict(person,bbox_xyxy=[round(v*(480/source_width if i%2==0 else preview_height/source_height))
                                              for i,v in enumerate(person['bbox_xyxy'])]) for person in people]
                for person in people:
                    x1,y1,x2,y2 = person['bbox_xyxy']
                    target_selected=store.identity.public([person],True)['state']=='visible'
                    color=(80,215,255) if target_selected else (112,240,176)
                    cv2.rectangle(frame, (x1,y1), (x2,y2), color, 3 if target_selected else 2)
                    cv2.putText(frame, person['label'], (x1,max(20,y1-8)),
                                cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2)
                encoded, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 65])
                timing.lap('縮小・描画・JPEG化', draw_started)
                if not encoded:
                    raise RuntimeError('Cannot encode preview')
                fps = 0. if previous is None else 1/max(.001,captured-previous)
                previous = captured
                store.publish(jpeg.tobytes(), people, captured=captured, stamp=stamp,
                              width=frame.shape[1], height=frame.shape[0], inference_ms=inference_ms,
                              fps=fps, camera=selected, detection_age_s=detection_age,
                              detection_fps=detection_fps)
        except Exception as error:
            store.unavailable('camera_error', '映像を取得できません。USB接続を確認してください', selected)
            print('CAMERA_ERROR', repr(error), flush=True)
        finally:
            capture.release()
            pipeline.reset()
        stop.wait(2)


def handler_for(store):
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            host=self.headers.get('Host','')
            origin=self.headers.get('Origin','')
            if urlsplit('http://'+host).hostname not in ('localhost','127.0.0.1','::1') or origin!='http://'+host:
                self.send_error(403);return
            if urlsplit(self.path).path!='/target' or self.headers.get('Content-Type','').split(';')[0]!='application/json':
                self.send_error(400);return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=1024:raise ValueError('Invalid request size')
                data=json.loads(self.rfile.read(length))
                if not isinstance(data,dict):raise ValueError('Invalid request')
                if data.get('action')=='release':store.identity.release()
                elif data.get('action')=='select':store.select_target(data.get('person_id'),data.get('frame_seq'))
                else:raise ValueError('Invalid action')
                body=json.dumps(dict(ok=True)).encode();code=200
            except (ValueError,TypeError) as error:
                body=json.dumps(dict(ok=False,message=str(error)),ensure_ascii=False).encode();code=409
            self.send_response(code);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(body)

        def do_GET(self):
            host = urlsplit('http://'+self.headers.get('Host','')).hostname
            if host not in ('localhost','127.0.0.1','::1'):
                self.send_error(403)
                return
            path = urlsplit(self.path).path
            status, jpeg = store.snapshot()
            if path == '/stream':
                self.stream_frames()
                return
            elif path in ('/status','/target-status'):
                if path=='/target-status':status=store.target_snapshot()
                body = json.dumps(status, ensure_ascii=False, allow_nan=False).encode()
                mime, code = 'application/json; charset=utf-8', 200
            elif path == '/frame.jpg':
                if jpeg is None:
                    self.send_error(503, 'No current camera frame')
                    return
                body, mime, code = jpeg, 'image/jpeg', 200
            elif path in ('/','/app.js'):
                body = (ROOT/('index.html' if path=='/' else 'app.js')).read_bytes()
                mime = 'text/html; charset=utf-8' if path=='/' else 'application/javascript; charset=utf-8'
                code = 200
            else:
                self.send_error(404)
                return
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' blob:; style-src 'self' 'unsafe-inline'; script-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass

        def stream_frames(self):
            # One connection avoids a network round trip for every JPEG.
            self.connection.settimeout(1.)
            self.send_response(200)
            self.send_header('Content-Type','application/octet-stream')
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('X-Server-Time',str(time.time()))
            self.end_headers()
            previous = None
            heartbeat = 0.
            try:
                while True:
                    status,jpeg = store.snapshot()
                    now=time.monotonic()
                    key=(status['frame_seq'],status['fresh'],status['state'])
                    if key == previous and now-heartbeat < .5:
                        time.sleep(.01)
                        continue
                    if key == previous:
                        jpeg = None
                    previous,heartbeat = key,now
                    metadata=json.dumps(status,ensure_ascii=True,allow_nan=False).encode()
                    body=jpeg or b''
                    self.wfile.write(struct.pack('!II',len(metadata),len(body))+metadata+body)
                    self.wfile.flush()
            except (OSError,TimeoutError):
                pass
        def log_message(self, *args):pass
    return Handler


def main():
    # Native inference allocations contain camera data; never persist a crash dump.
    resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    # Linux apport can collect piped cores even with a zero RLIMIT_CORE.
    # PR_SET_DUMPABLE=4 is defined in linux/prctl.h on the Pi.
    if ctypes.CDLL(None,use_errno=True).prctl(4,0,0,0,0)!=0:
        raise OSError(ctypes.get_errno(),'Cannot disable camera memory dumps')
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8770)
    parser.add_argument('--device')
    parser.add_argument('--width',type=int,default=640)
    parser.add_argument('--height',type=int,default=480)
    args = parser.parse_args()
    if (args.width,args.height) not in ((640,480),(1280,720)):
        parser.error('Supported capture sizes: 640x480 or 1280x720')
    if args.device and not re.fullmatch(r'/dev/(video\d+|v4l/by-id/[^/]+-video-index0)', args.device):
        parser.error('Use a USB video device from /dev/video* or /dev/v4l/by-id/*-video-index0')
    store, stop = FrameStore(), threading.Event()
    server = ThreadingHTTPServer(('127.0.0.1',args.port), handler_for(store))
    camera_thread=threading.Thread(target=worker, args=(store,stop,args.device,args.width,args.height), daemon=True)
    camera_thread.start()
    print(f'CAMERA_PREVIEW http://127.0.0.1:{args.port} ; motion disabled ; images not recorded', flush=True)
    try:server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:pass
    finally:
        stop.set();server.server_close();camera_thread.join(10)
        store.unavailable('stopped','検知を終了しました')


if __name__ == '__main__':main()
