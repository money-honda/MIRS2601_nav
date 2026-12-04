"""Build the isolated gaze test from the already verified body-test supervisor."""
from pathlib import Path
here=Path(__file__).resolve().parent;source=here.parent/'body-approach-test-20261112'
for name in ['controller.py','run_test.py','bridge.py','test_ros_body.py','test_policy.py','start_test.sh']:
    text=(source/name).read_text(encoding='utf-8')
    text=text.replace('body-approach-test-20261112','gaze-approach-test-20261113').replace('/body_test/','/gaze_test/')
    text=text.replace('BodyApproach','GazeApproach').replace('body-test:','gaze-test:').replace('body_test','gaze_test')
    text=text.replace('from body_target import','from gaze_target import').replace('127.0.0.1:8770/target-status','127.0.0.1:8772/status')
    text=text.replace('体検出テスト','顔向き接近テスト').replace('顔を向ける必要はありません。','最初だけカメラを向いてください。')
    # Keep the shared body-test invocation lock so the two tests cannot overlap.
    text=text.replace('logs/gaze-approach-test.lock','logs/body-approach-test.lock')
    text=text.replace("'body-test-'", "'gaze-test-'")
    text=text.replace('体検出の配信元','顔向き検出の配信元').replace('体の初回確認待ち','顔向きの初回確認待ち')
    text=text.replace('対象は約1.5m先で1人','対象は前方5m以内で1人').replace('体とLiDAR','顔向きとLiDAR').replace('体・距離確認','顔向き・距離確認')
    if name=='controller.py':
        text=text.replace('from gaze_target import target_from_status','from gaze_target import target_from_status,reference_range')
        text=text.replace('from gaze_target import target_from_status,reference_range',
                          'from gaze_target import target_from_status\nfrom gaze_acquisition import acquire\nfrom gaze_surface_track import SurfaceTrack,ReflectionPending')
        text=text.replace('track=base.SurfaceTrack(', 'track=SurfaceTrack(')
        a=text.index('            u=self.target.bbox[0]');b=text.index('            track=',a)
        text=text[:a]+"            bearing=self.range_details['bearing_rad']\n"+text[b:]
        text=text.replace('    def start(self,request,response):','''    def control_one_look(self):
        try:super().control_one_look()
        except ReflectionPending:
            self.zero()
            self.state='waiting_distance' if self.motion_active else 'measuring'
            self.message='対象の反射を再確認中・出力ゼロ'

    def distance(self,predicted):
        # Fixed 1.5m reference is intentionally unused in this 5m test.
        now=self.clock();choices=[];failure=None
        for scan,received in self.scans:
            at=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            if time.monotonic()-received<=.5 and -.1<=now-at<=.5 and abs(at-self.target.stamp)<=.2:
                choices.append((abs(at-self.target.stamp),at,scan))
        for skew,at,scan in sorted(choices,key=lambda item:item[:2]):
            try:
                live,laser=self.verified_scan(scan)
                result=acquire(live.points,self.config,self.body_box)
            except (base.TransformException,base.RawScanPending,ValueError) as error:
                failure=error;continue
            self.live=live;self.lidar_range=result['distance_m'];self.lidar_stamp=at
            self.range_details=dict(result,scan_age_s=now-at,camera_scan_skew_s=skew)
            return self.lidar_range
        if failure:raise ValueError(str(failure))
        raise base.WaitingForScan('画像と同時刻のLiDARデータを待っています')

    def start(self,request,response):''')
    if name=='test_ros_body.py':
        a=text.index('        data=dict(');b=text.index('        node.on_target',a)
        text=text[:a]+'''        data=dict(fresh=True,capture_stamp=node.clock(),session_id='synthetic',
                  face_detected=True,facing_robot=True,yaw_deg=0.,pitch_deg=0.,
                  native_width=3840,native_height=2160,
                  head_box=[3840*.47,700,3840*.53,1000])
'''+text[b:]
        text=text.replace("data['people']=[]", "data['face_detected']=False;data['facing_robot']=False")
        text=text.replace('body_without_face_and_without_continuing_body_confirmation','single_facing_observation_then_lidar_only')
        text=text.replace('def spin(seconds,approach=False,heartbeat=True):','def spin(seconds,approach=False,heartbeat=True,speed=.1):')
        text=text.replace('distance-.1*(now-previous)','distance-speed*(now-previous)')
        text=text.replace("        result['arrived_at_1m']=True", """        result['arrived_at_1m']=True
        spin(.6);distance=5.2;acquire()
        reflect=False;spin(.15)
        assert node.motion_active and node.output==(0.,0.)
        reflect=True;spin(.15)
        assert node.motion_active and node.state=='approaching'
        result['brief_missing_reflection_zero_then_recovery']=True
        spin(9.,approach=True,speed=.5)
        assert node.state=='arrived' and node.output==(0.,0.),node.message
        result['far_acquisition_beyond_5m_lidar_then_1m_stop']=True""")
        text=text.replace('reflect=False;spin(.2)','reflect=False;spin(.45)')
        text=text.replace('distance=1.5;reflect=True;blocked=False','distance=1.5;reflect=True;blocked=False;split_reflection=False')
        text=text.replace('for a in (-.02,-.01,0,.01,.02)] if reflect else []',
                          'for radius in ((distance-.06,distance+.06) if split_reflection else (distance,)) for a in (-.02,-.01,0,.01,.02)] if reflect else []')
        text=text.replace('(distance*math.cos(a),distance*math.sin(a))','(radius*math.cos(a),radius*math.sin(a))')
        text=text.replace("        result['brief_missing_reflection_zero_then_recovery']=True", """        result['brief_missing_reflection_zero_then_recovery']=True
        split_reflection=True;spin(.15)
        assert node.motion_active and node.output==(0.,0.)
        split_reflection=False;spin(.15)
        assert node.motion_active and node.state=='approaching'
        result['ambiguous_reflections_zero_then_recover']=True""")
    (here/('test_ros_gaze.py' if name=='test_ros_body.py' else name)).write_text(text,encoding='utf-8',newline='\n')
tracker=(here.parent/'approach-until-1m-20261110/candidate/tools/camera_approach/one_look_track.py').read_text(encoding='utf-8')
assert tracker.count('.6<=distance<=5:')==1 and tracker.count('.6<=r<=5 ')==1
tracker=tracker.replace('.6<=distance<=5:','.6<=distance<=5.5:').replace('.6<=r<=5 ','.6<=r<=5.5 ')
tracker=tracker.replace('class SurfaceTrack:', 'class ReflectionPending(Exception):pass\n\n\nclass SurfaceTrack:')
assert tracker.count("if not candidates:self.fail('Tracked person reflection was lost')")==1
tracker=tracker.replace("if not candidates:self.fail('Tracked person reflection was lost')", """if not candidates:
            if self.last_stamp is not None and now-self.last_stamp<=.35:
                raise ReflectionPending('Wait at zero output for the same reflection')
            self.fail('Tracked person reflection was lost')""")
tracker=tracker.replace("if len(candidates)>1:self.fail('Multiple target reflections; identity is ambiguous')", """if len(candidates)>1:
            best,second=candidates[:2]
            certain=(self.last_stamp is not None and best[0]<=.06+.3*dt and second[0]-best[0]>=.06)
            if not certain:
                if self.last_stamp is not None and now-self.last_stamp<=.35:
                    raise ReflectionPending('Ambiguous reflections; wait at zero output')
                self.fail('複数の反射があり対象を特定できません')""")
(here/'gaze_surface_track.py').write_text(tracker,encoding='utf-8',newline='\n')
