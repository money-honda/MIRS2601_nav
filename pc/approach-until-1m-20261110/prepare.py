from pathlib import Path
import hashlib,json,difflib,shutil
HERE=Path(__file__).resolve().parent
files={p.relative_to(HERE/'current').as_posix():p.read_text(encoding='utf-8') for p in (HERE/'current').rglob('*') if p.is_file()}
before=dict(files)
n='tools/camera_approach/local_approach_settings.py';s=files[n]
s=s.replace('max_duration_s: float = 3.','max_duration_s: float | None = None')
s=s.replace('for v in self.__dict__.values()',"for k,v in self.__dict__.items() if not (k=='max_duration_s' and v is None)")
s=s.replace('1<=self.max_duration_s<=30 and', '(self.max_duration_s is None or 1<=self.max_duration_s<=30) and')
files[n]=s
n='tools/camera_approach/one_look_track.py';s=files[n]
s=s.replace("        if now-self.created>8.:self.fail('One-look tracking time limit')\n",'')
files[n]=s
n='tools/camera_approach/camera_lidar_navigation.py';s=files[n]
s=s.replace('self.one_look=None;self.range_details=None;', 'self.progress_at=None;self.progress_range=None;self.one_look=None;self.range_details=None;')
s=s.replace('self.progress_at=None;', 'self.observer_heartbeat_at=None;self.progress_at=None;')
s=s.replace("('stop',self.stop)","('stop',self.stop),('heartbeat',self.heartbeat)")
s=s.replace('    def control_one_look(self):',"""    def heartbeat(self,request,response):
        response.success=bool(self.motion_active)
        response.message='Alive' if self.motion_active else 'Approach is not running'
        if self.motion_active:self.observer_heartbeat_at=time.monotonic()
        return response
    def control_one_look(self):""")
s=s.replace('        self.sensors_ready();self.person();now=self.clock()',"""        self.sensors_ready();self.person();now=self.clock()
        if self.motion_active and self.settings.max_duration_s is None and (self.observer_heartbeat_at is None or time.monotonic()-self.observer_heartbeat_at>1.5):
            raise ValueError('実行コマンドとの接続が途切れたため停止しました')""")
s=s.replace('if self.motion_active and time.monotonic()-self.started>=self.settings.max_duration_s:',
    'if self.motion_active and self.settings.max_duration_s is not None and time.monotonic()-self.started>=self.settings.max_duration_s:')
s=s.replace("self.started=time.monotonic();self.turn=TurnPulse(self.settings);self.zero()",
    "self.started=time.monotonic();self.observer_heartbeat_at=self.started;self.progress_at=self.started;self.progress_range=self.lidar_range;self.turn=TurnPulse(self.settings);self.zero()")
s=s.replace("response.success=True;response.message=f'Approach enabled, <= {self.settings.linear_mps:g} m/s, <= {self.settings.max_duration_s:g} s'",
    "response.success=True;response.message=f'Approach enabled, <= {self.settings.linear_mps:g} m/s; '+('until 1 m' if self.settings.max_duration_s is None else f'<= {self.settings.max_duration_s:g} s')")
anchor='        if self.one_look.frames<3:'
assert anchor in s
s=s.replace(anchor,"""        if self.motion_active:
            if self.progress_range is None or self.lidar_range<=self.progress_range-.03:
                self.progress_range=self.lidar_range;self.progress_at=time.monotonic()
            elif time.monotonic()-self.progress_at>8.:
                raise ValueError('8秒間接近が進まないため停止しました')
"""+anchor)
files[n]=s
n='updates/person-approach-trial-20261110/launch_approach.py';files[n]=files[n].replace('max_duration_s=3.','max_duration_s=None')
n='updates/one-look-approach-20261110/run_once.py';s=files[n]
s=s.replace('one-shot <=0.20 m/s, <=3 s trial','one-shot approach until 1 m')
s=s.replace('max_duration_s=3.','max_duration_s=None')
s=s.replace('settings.max_duration_s<=3.','settings.max_duration_s is None')
s=s.replace('User explicitly permitted one <=0.20 m/s, <=3 s trial if ready','User requested approach until 1 m; physical readiness required before running')
s=s.replace("report['motion_started']=True;end=time.monotonic()+3.6","report['motion_started']=True;last_heartbeat=0.")
s=s.replace('    while time.monotonic()<end:\n        spin(.03);s=fresh(\'controller\')',"    while True:\n        spin(.03);s=fresh('controller')\n        if child.poll() is not None or not s:\n            report['abort_reason']='Controller stopped or status became stale';break")
s=s.replace("    else:report['abort_reason']='Observer time limit'\n",'')
anchor="            report['controller_result']=dict(s);break"
assert anchor in s
s=s.replace(anchor,anchor+"\n        if time.monotonic()-last_heartbeat>.25:\n            heartbeat=call('heartbeat')\n            if not heartbeat.success:\n                report['abort_reason']='Controller heartbeat was rejected';break\n            last_heartbeat=time.monotonic()")
files[n]=s
manifest={'before':{},'candidate':{}};patch=[]
for name,s in files.items():
 if name.endswith('trial-source-hashes.json'):continue
 compile(s,name,'exec')
 p=HERE/'candidate'/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(s,encoding='utf-8',newline='\n')
 manifest['before'][name]=hashlib.sha256((HERE/'current'/name).read_bytes()).hexdigest()
 manifest['candidate'][name]=hashlib.sha256(p.read_bytes()).hexdigest()
 patch.extend(difflib.unified_diff(before[name].splitlines(True),s.splitlines(True),fromfile=name+'.before',tofile=name))
n='updates/one-look-approach-20261110/trial-source-hashes.json'
data=json.loads(files[n]);data.update(manifest['candidate'])
p=HERE/'candidate'/n;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(data,indent=2),encoding='utf-8')
manifest['before'][n]=hashlib.sha256((HERE/'current'/n).read_bytes()).hexdigest();manifest['candidate'][n]=hashlib.sha256(p.read_bytes()).hexdigest()
(HERE/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
(HERE/'changes.patch').write_text(''.join(patch),encoding='utf-8')
print('Prepared',len(manifest['candidate']),'files; no motion')
