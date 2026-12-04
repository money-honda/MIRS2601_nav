"""UI-only fixture on port 8769. Never imports or proxies robot controls."""
import json,math,time
from pathlib import Path
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler

ROOT=Path(__file__).resolve().parent


def fixture():
    angle=.23;c,s=math.cos(angle),math.sin(angle);w=h=160;r=.05;data=[-1]*(w*h)
    for iy in range(h):
        for ix in range(w):
            x,y=(ix+.5)*r-4,(iy+.5)*r-4
            rx,ry=c*x+s*y,-s*x+c*y
            if abs(rx)<2.8 and abs(ry)<2.2:data[iy*w+ix]=0
            if (abs(abs(rx)-2.8)<.07 and abs(ry)<2.2) or (abs(abs(ry)-2.2)<.07 and abs(rx)<2.8):data[iy*w+ix]=100
    points=[]
    for side in range(4):
        for i in range(130):
            p=-1+2*i/129
            x,y=((p*2.8,2.2) if side==0 else (2.8,-p*2.2) if side==1 else (-p*2.8,-2.2) if side==2 else (-2.8,p*2.2))
            points.append([c*x-s*y,s*x+c*y])
    now=time.time()
    return {'received_at':now,'map_received_at':now,'map':{'info':{'width':w,'height':h,'resolution':r,'origin':{'position':{'x':-4,'y':-4}},'map_load_time':{'sec':999999001,'nanosec':0}},'data':data},
            'transforms':{},'scan_in_map_received_at':now,'scan_in_map':{'points':points,'robot_pose':{'x':0,'y':0,'a':math.pi/2+.23},'header':{'stamp':{'sec':int(now*4),'nanosec':0}}},
            'navigation':{'state':'offline','active':False,'message':'模擬地図：走行操作は接続されていません'}}


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path=='/state':data=json.dumps(fixture()).encode();mime='application/json'
        elif self.path=='/map_view.js':data=(ROOT/'map_view.js').read_bytes();mime='text/javascript'
        elif self.path=='/':
            text=(ROOT/'live-map.html').read_text(encoding='utf8').replace('<main>','<main><p style="background:#fff0c2;padding:10px;margin-bottom:12px">操作確認用の模擬地図です。実機には接続していません。</p>')
            data=text.encode();mime='text/html; charset=utf-8'
        else:self.send_error(404);return
        self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
    def do_POST(self):self.send_error(403,'Preview has no robot controls')
    def log_message(self,*args):pass


if __name__=='__main__':ThreadingHTTPServer(('127.0.0.1',8769),Handler).serve_forever()
