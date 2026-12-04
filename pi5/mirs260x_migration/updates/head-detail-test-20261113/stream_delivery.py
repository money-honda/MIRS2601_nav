"""Bounded latest-frame MJPEG delivery. No per-client image queues."""
import socket,threading,time

class LatestFrames:
    def __init__(self):
        self.condition=threading.Condition();self.seq=0;self.at=0.;self.images={}
    def publish(self,full,head):
        with self.condition:
            self.seq+=1;self.at=time.monotonic();self.images={'full':full,'head':head}
            self.condition.notify_all()
    def next(self,channel,previous,timeout=.5):
        with self.condition:
            self.condition.wait_for(lambda:self.seq!=previous and time.monotonic()-self.at<2,timeout=timeout)
            if self.seq==previous or time.monotonic()-self.at>=2:return None
            return self.seq,self.images.get(channel)

def stream(handler,frames,channel,stop):
    handler.connection.settimeout(3.)
    handler.connection.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
    handler.send_response(200)
    handler.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
    handler.send_header('Cache-Control','no-store')
    handler.send_header('X-Content-Type-Options','nosniff')
    handler.end_headers();previous=-1
    try:
        while not stop.is_set():
            item=frames.next(channel,previous)
            if item is None:continue
            previous,data=item
            if data is None:continue
            header=('--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data))+
                    '\r\nX-Frame-Id: '+str(previous)+'\r\n\r\n').encode()
            handler.wfile.write(header+data+b'\r\n');handler.wfile.flush()
            # A slow write resumes with frames.next(): only the newest survives.
    except (OSError,TimeoutError):pass
