"""Loopback UI and navigation proxy used by the Pi-hosted map server."""
import json,secrets,threading,time,http.client,subprocess,os
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
from pathlib import Path
root=Path(__file__).resolve().parent
TOKEN=secrets.token_urlsafe(32)
navigation={'state':'offline','message':'目的地移動に未接続です。Piでmake upを実行し、LiDARとESP32の状態を確認してください','active':False}
nav_lock=threading.Lock()
connections={key:{'lock':threading.Lock(),'connection':None} for key in ('status','control','stop')}

def nav_call(path,body=None):
    entry=connections['status' if path=='status' else 'stop' if path=='stop' else 'control']
    with entry['lock']:
        try:
            if entry['connection'] is None:entry['connection']=http.client.HTTPConnection('127.0.0.1',8767,timeout=8)
            connection=entry['connection'];data=json.dumps(body).encode() if body is not None else None
            connection.request('POST' if data else 'GET','/'+('status' if path=='warmup' else path),body=data,headers={'Content-Type':'application/json'} if data else {})
            response=connection.getresponse();result=json.loads(response.read())
            return response.status,result
        except (OSError,ValueError,http.client.HTTPException):
            if entry['connection'] is not None:entry['connection'].close()
            entry['connection']=None
            return 503,{'ok':False,'error':'Piの目的地移動処理に接続できません'}

def poll_navigation():
    global navigation
    last_recovery=0.
    while True:
        code,result=nav_call('status')
        with nav_lock:
            if code==200:
                navigation=result;navigation['bridge_received_at']=time.time()
            elif time.time()-navigation.get('bridge_received_at',0)>3:
                navigation={'state':'offline','message':'目的地移動に未接続です。Piでmake upを実行し、LiDARとESP32の状態を確認してください','active':False}
        if code==200 and connections['control']['connection'] is None:nav_call('warmup')
        if code!=200 and os.environ.get('MIRS_DISABLE_WSL_RECOVERY')!='1' and time.monotonic()-last_recovery>15:
            last_recovery=time.monotonic()
            for key in ('control','stop'):
                entry=connections[key]
                if entry['lock'].acquire(blocking=False):
                    try:
                        if entry['connection'] is not None:entry['connection'].close()
                        entry['connection']=None
                    finally:entry['lock'].release()
            try:
                subprocess.run(['wsl','-d','Ubuntu-24.04','-u','money','--','python3','/home/money/lidar-pc-view/start-navigation-tunnel.py'],
                               stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=12,
                               creationflags=subprocess.CREATE_NO_WINDOW if os.name=='nt' else 0)
            except (OSError,subprocess.TimeoutExpired):pass
        time.sleep(.5)

class Handler(BaseHTTPRequestHandler):
    def local_host(self):return self.headers.get('Host') in ('127.0.0.1:8766','localhost:8766')
    def send_json(self,value,status=200):
        self.send_bytes(json.dumps(value,ensure_ascii=False,allow_nan=False).encode('utf-8'),'application/json',status)
    def send_bytes(self,data,mime,status=200):
        self.send_response(status);self.send_header('Content-Type',mime);self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff');self.send_header('Content-Length',str(len(data)));self.end_headers()
        try:self.wfile.write(data)
        except (BrokenPipeError,ConnectionResetError):pass
    def do_GET(self):
        if not self.local_host():self.send_error(403);return
        if self.path=='/api/walls':
            code,result=nav_call('walls');self.send_json(result,code);return
        if self.path=='/virtual_wall_ui.js':
            self.send_bytes((root/'virtual_wall_ui.js').read_bytes(),'text/javascript; charset=utf-8');return
        if self.path=='/api/session':self.send_json({'token':TOKEN});return
        if self.path=='/map_view.js':
            self.send_bytes((root/'map_view.js').read_bytes(),'text/javascript; charset=utf-8');return
        if self.path=='/state':
            try:state=json.loads((root/'live-map-state.json').read_text(encoding='utf-8'))
            except (OSError,ValueError):state={'received_at':0,'map':None,'transforms':{}}
            with nav_lock:state['navigation']=dict(navigation)
            state['bridge_server_time']=time.time()
            self.send_json(state);return
        if self.path not in ('/','/index.html'):self.send_error(404);return
        self.send_bytes((root/'live-map.html').read_bytes(),'text/html; charset=utf-8')
    def do_POST(self):
        if (not self.local_host() or self.headers.get('Origin')!='http://'+self.headers.get('Host','')
            or self.headers.get('X-MIRS-Token')!=TOKEN
            or self.headers.get('Content-Type','').split(';')[0]!='application/json'):
            self.send_json({'error':'操作元を確認できません。ページを開き直してください'},403);return
        op=self.path.removeprefix('/api/nav/')
        if self.path!='/api/nav/'+op or op not in ('preview','start','stop','heartbeat','walls'):self.send_error(404);return
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<(65536 if op=='walls' else 8192):raise ValueError()
            body=json.loads(self.rfile.read(size))
            if not isinstance(body,dict):raise ValueError()
        except ValueError:self.send_json({'error':'操作データが不正です'},400);return
        code,result=nav_call(op,body);self.send_json(result,code)
    def log_message(self,*args):pass

