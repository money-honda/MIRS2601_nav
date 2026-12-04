"""Local USB-camera preview. No ROS imports, motor interface, or image recording."""
import argparse
import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
import cv2
from detector import PersonDetector
from state import FrameStore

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


def worker(store, stop, device=None):
    try:
        detector = PersonDetector()
    except Exception as error:
        store.unavailable('model_error', '検知モデルを読み込めません。起動ログを確認してください')
        print('MODEL_ERROR', repr(error), flush=True)
        return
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
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            capture.set(cv2.CAP_PROP_FPS, 15)
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            previous = None
            while not stop.is_set():
                ok, frame = capture.read()
                captured, stamp = time.monotonic(), time.time()
                if not ok or frame is None or not frame.size:
                    raise RuntimeError('Camera frame unavailable')
                people = detector.detect(frame)
                inference_ms = (time.monotonic()-captured)*1000
                for person in people:
                    x1,y1,x2,y2 = person['bbox_xyxy']
                    cv2.rectangle(frame, (x1,y1), (x2,y2), (112,240,176), 2)
                    cv2.putText(frame, f"{person['confidence']*100:.0f}%", (x1,max(20,y1-8)),
                                cv2.FONT_HERSHEY_SIMPLEX, .65, (112,240,176), 2)
                encoded, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if not encoded:
                    raise RuntimeError('Cannot encode preview')
                fps = 0. if previous is None else 1/max(.001,captured-previous)
                previous = captured
                store.publish(jpeg.tobytes(), people, captured=captured, stamp=stamp,
                              width=frame.shape[1], height=frame.shape[0], inference_ms=inference_ms,
                              fps=fps, camera=selected)
                stop.wait(max(0., .125-(time.monotonic()-captured)))
        except Exception as error:
            store.unavailable('camera_error', '映像を取得できません。USB接続を確認してください', selected)
            print('CAMERA_ERROR', repr(error), flush=True)
        finally:
            capture.release()
        stop.wait(2)


def handler_for(store):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            host = urlsplit('http://'+self.headers.get('Host','')).hostname
            if host not in ('localhost','127.0.0.1','::1'):
                self.send_error(403)
                return
            path = urlsplit(self.path).path
            status, jpeg = store.snapshot()
            if path == '/status':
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
        def log_message(self, *args):pass
    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8770)
    parser.add_argument('--device')
    args = parser.parse_args()
    if args.device and not re.fullmatch(r'/dev/(video\d+|v4l/by-id/[^/]+-video-index0)', args.device):
        parser.error('Use a USB video device from /dev/video* or /dev/v4l/by-id/*-video-index0')
    store, stop = FrameStore(), threading.Event()
    server = ThreadingHTTPServer(('127.0.0.1',args.port), handler_for(store))
    threading.Thread(target=worker, args=(store,stop,args.device), daemon=True).start()
    print(f'CAMERA_PREVIEW http://127.0.0.1:{args.port} ; motion disabled ; images not recorded', flush=True)
    try:server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:pass
    finally:stop.set();server.server_close();store.unavailable('stopped','検知を終了しました')


if __name__ == '__main__':main()
