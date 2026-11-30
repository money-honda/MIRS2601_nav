"""Test the actual callbacks, planning grid and shared speed calculations."""
import ast,contextlib,json,math,sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS,MethodType
from unittest.mock import patch,Mock
import numpy as np
HERE=Path(__file__).resolve().parent;TOOLS=HERE/'candidate/tools'
sys.path.insert(0,str(TOOLS))
import motion_settings as settings
import navigation_policy as policy
from pin_nav_core import Grid,follow,wrap,planning_bounds,avoidance_path
from front_obstacle_logic import StopGate
from robot_geometry import GEOMETRY,motion_clear

class Twist:
    def __init__(self):self.linear=NS(x=0.);self.angular=NS(z=0.)
class Publisher:
    def __init__(self):self.values=[]
    def publish(self,msg):self.values.append(msg)
    def get_subscription_count(self):return 1

def callback(file,clsname,name):
    cls=next(n for n in ast.parse((TOOLS/file).read_text(encoding='utf-8')).body if isinstance(n,ast.ClassDef) and n.name==clsname)
    fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name==name)
    scope=dict(vars(policy));scope.update(time=NS(monotonic=lambda:100.),math=math,json=json,Twist=Twist,String=NS,
        GEOMETRY=GEOMETRY,motion_clear=motion_clear,TransformException=RuntimeError,TransformPending=RuntimeError,
        Grid=Grid,follow=follow,wrap=wrap,planning_bounds=planning_bounds,avoidance_path=avoidance_path,
        message_to_ordereddict=lambda x:x)
    exec(compile(ast.Module(body=[fn],type_ignores=[]),file,'exec'),scope)
    return scope[name]

@contextlib.contextmanager
def config(stop,minimum=.1,maximum=.1):
    with patch.multiple(policy,OBSTACLE_STOP_ENABLED=stop,MIN_LINEAR_SPEED=minimum,
                        MAX_LINEAR_SPEED=maximum,CAUTIOUS_SPEED=minimum):yield

def guard(v=.1,w=0.):
    cmd=Twist();cmd.linear.x=v;cmd.angular.z=w
    r=NS(command=cmd,command_at=100.,pending=None,scan_at=100.,clear=False,reason='front_obstacle',nearest=.25,
        points=[(.25,0)],healthy=True,live=NS(healthy=True,points=[(.25,0)],direction_clear=lambda *a,**k:(False,'blocked')),
        output=Publisher(),status=Publisher(),gate=StopGate(),known_free=lambda *a:False,
        firmware_mode_ok=True,firmware_mode_at=100.,fresh=lambda:True,endpoints=lambda:True)
    r.moving=lambda:abs(r.command.linear.x)>1e-6 or abs(r.command.angular.z)>1e-6
    return r

def info():return {'width':200,'height':200,'resolution':.05,'origin':{'position':{'x':0.,'y':0.},'orientation':{'z':0.,'w':1.}}}
def nav():
    pose={'x':3.,'y':3.,'a':0.};data=[0]*40000;data[60*200+65]=100
    r=NS(map=NS(info=info(),data=data),live=NS(healthy=True,points=[(.25,0)],world_points=lambda p:[(3.25,3.)],
         allows=lambda *a,**k:(False,'body_obstacle')),live_pose=pose,pose=pose,goal=[3.8,3.],path=[[3.,3.],[3.8,3.]],index=1,
         heartbeat_at=100.,seq=1,started=99.,previous_pose=pose,previous_confirmed_pose=pose,localized_pose=pose,
         progress_pose=pose,progress_at=100.,publisher=Publisher(),travel_direction=1,arrival_tolerance=.05,
         active=lambda:True,ready=lambda:pose,count_publishers=lambda topic:1,wait_at=None,command_speed=.05,speed_at=99.9)
    for name in ('make_grid','motion_allowed','wait_obstacle','control'):
        setattr(r,name,MethodType(callback('pin_navigation.py','PinNavigation',name),r))
    r.zero=lambda:setattr(r,'command_speed',0.)
    r.grid=r.make_grid(pose,r.goal)
    return r

class SettingsTests(unittest.TestCase):
    def test_bad_values_rejected(self):
        for args in [(1,.1,.2),(True,0,.1),(True,-.1,.1),(True,.2,.1),(True,True,.2),(True,math.nan,.2),(False,.1,math.inf)]:
            with self.assertRaises(ValueError):settings.validate(*args,.5)
        self.assertEqual(settings.validate(False,.04,.2,.5)['max_linear_speed_mps'],.2)
    def test_obstacle_switch_real_guard(self):
        for stop in (True,False):
            with config(stop):
                r=guard();callback('front_obstacle_stop.py','FrontStop','tick')(r)
                self.assertEqual(r.output.values[-1].linear.x,0. if stop else .1)
                status=json.loads(r.status.values[-1].data)
                self.assertIs(status['obstacle_stop_enabled'],stop)
                self.assertEqual(status['motion_settings_id'],policy.MOTION_SETTINGS_ID)
    def test_off_does_not_bypass_faults_reverse_or_zero(self):
        with config(False):
            for fault in ('stale_scan','invalid_scan','stale_command','endpoints','firmware','stale_firmware','reverse','nan','infinite','zero'):
                r=guard(.1,.8)
                if fault=='stale_scan':r.fresh=lambda:False
                if fault=='invalid_scan':r.healthy=False
                if fault=='stale_command':r.command_at=99.
                if fault=='endpoints':r.endpoints=lambda:False
                if fault=='firmware':r.firmware_mode_ok=False
                if fault=='stale_firmware':r.firmware_mode_at=99.
                if fault=='reverse':r.command.linear.x=-.1
                if fault=='nan':r.command.angular.z=math.nan
                if fault=='infinite':r.command.linear.x=math.inf
                if fault=='zero':r.command.linear.x=r.command.angular.z=0.
                callback('front_obstacle_stop.py','FrontStop','tick')(r)
                self.assertEqual((r.output.values[-1].linear.x,r.output.values[-1].angular.z),(0.,0.),fault)
    def test_map_retained_and_only_planning_ignores_obstacles(self):
        for stop in (True,False):
            with config(stop):
                r=nav();before=list(r.map.data)
                if stop:
                    with self.assertRaises(ValueError):r.grid.plan((3.,3.),r.goal)
                else:self.assertEqual(r.grid.plan((3.,3.),r.goal),[[3.,3.],r.goal])
                r.control()
                self.assertEqual(r.map.data,before);self.assertEqual(r.map.data[60*200+65],100)
                if stop:self.assertEqual(r.state,'waiting_obstacle')
                else:
                    self.assertEqual(r.state,'moving');self.assertGreater(r.publisher.values[-1].linear.x,0.)
                    self.assertEqual(len(r.path),2)
    def test_minimum_maximum_and_no_fixed_point_one(self):
        for minimum,maximum in ((.04,.12),(.15,.2),(.1,.1)):
            with config(False,minimum,maximum):
                grid=NS(segment=lambda *a:True);pose={'x':0.,'y':0.,'a':0.}
                for distance in (.13,.2,.8):
                    v,w,_,_=follow(pose,[[0.,0.],[distance,0.]],1,grid)
                    self.assertGreaterEqual(v,minimum);self.assertLessEqual(v,maximum)
                near=follow(pose,[[0.,0.],[.13,0.]],1,grid)[0]
                self.assertAlmostEqual(near,min(maximum,max(minimum,.35*.13)))
                self.assertEqual(policy.guarded_linear(10.,0.,None),maximum)
                self.assertEqual(policy.speed_limit(None,0.,0.,.8,.8),maximum)
                self.assertEqual(follow(pose,[[0.,0.],[.05,0.]],1,grid)[0],0.)
                self.assertEqual(follow(pose,[[0.,0.],[0.,.8]],1,grid)[0],0.)
                self.assertEqual(follow(pose,[[0.,0.],[.8,0.]],1,grid,10.)[0],maximum)
                self.assertEqual(policy.ramp_speed(0.,maximum,.1),0.)
                self.assertLess(policy.ramp_speed(minimum,0.,.1),minimum)
    def test_settings_mismatch_blocks_navigation(self):
        r=NS(map=object(),map_at=100.,guard={'policy_version':policy.POLICY_VERSION,'motion_settings_id':'old'},guard_at=100.)
        with self.assertRaisesRegex(ValueError,'設定が一致'):
            callback('pin_navigation.py','PinNavigation','ready')(r)
    def test_on_preserves_near_stop_and_off_preserves_scan_requirement(self):
        with config(True):
            r=nav();self.assertFalse(r.motion_allowed(.1,0,r.pose)[0])
        with config(False):
            r=nav();self.assertTrue(r.motion_allowed(.1,0,r.pose)[0]);r.live.healthy=False
            self.assertFalse(r.motion_allowed(.1,0,r.pose)[0])
    def test_reload_refuses_active_navigation_without_stopping(self):
        import reload_motion
        fake=NS(owns=Mock(return_value=True),stop_owned=Mock(),get_json=Mock(return_value={'active':True}))
        with patch.dict(sys.modules,{'live_view_recovery':fake}),patch.object(reload_motion,'wait_zero_output') as zero:
            with self.assertRaises(RuntimeError):reload_motion.reload_motion(Path('/root'),Mock(),lambda name:[12] if name=='pin_navigation.py' else [13])
            fake.stop_owned.assert_not_called();zero.assert_not_called()

class AngularSettingsTests(unittest.TestCase):
    def test_invalid_angular_limits_rejected(self):
        for value in (0,-.1,True,None,'0.5',math.nan,math.inf,-math.inf):
            with self.subTest(value=value),self.assertRaises(ValueError):
                settings.validate(False,.3,.3,value)
        self.assertEqual(settings.validate(False,.3,.3,.5)['max_angular_speed_rad_s'],.5)

    def test_shared_parameter_changes_both_turn_directions_and_guard(self):
        pose={'x':0.,'y':0.,'a':0.};grid=NS(segment=lambda *a:True)
        for ceiling in (.15,.5,.8):
            with patch.object(policy,'MAX_ANGULAR_SPEED',ceiling),config(False,.3,.3):
                for side in (-1,1):
                    v,w,_,_=follow(pose,[[0.,0.],[0.,side*.8]],1,grid)
                    self.assertEqual(v,0.)
                    self.assertEqual(w,side*ceiling)
                    for requested in (w,side*10.):
                        r=guard(0.,requested)
                        callback('front_obstacle_stop.py','FrontStop','tick')(r)
                        self.assertEqual(r.output.values[-1].angular.z,side*ceiling)
                        self.assertEqual(r.output.values[-1].linear.x,0.)
                        self.assertEqual(json.loads(r.status.values[-1].data)['max_angular_speed_rad_s'],ceiling)

    def test_small_heading_error_still_slows_and_alignment_stops(self):
        pose={'x':0.,'y':0.,'a':0.};grid=NS(segment=lambda *a:True)
        with patch.object(policy,'MAX_ANGULAR_SPEED',.5),config(False,.3,.3):
            for side in (-1,1):
                path=[[0.,0.],[.8*math.cos(.1),side*.8*math.sin(.1)]]
                v,w,_,_=follow(pose,path,1,grid)
                self.assertAlmostEqual(w,side*.09)
                self.assertEqual(v,.3)
            self.assertEqual(follow(pose,[[0.,0.],[.8,0.]],1,grid)[1],0.)
            self.assertEqual(follow(pose,[[0.,0.],[.05,0.]],1,grid)[:2],(0.,0.))
            r=guard(0.,0.);callback('front_obstacle_stop.py','FrontStop','tick')(r)
            self.assertEqual(r.output.values[-1].angular.z,0.)

    def test_clearance_check_uses_same_ceiling(self):
        for ceiling in (.15,.5,.8):
            with patch.object(policy,'MAX_ANGULAR_SPEED',ceiling):
                r=NS(pose=object(),motion_allowed=Mock(return_value=(True,'clear')))
                self.assertTrue(callback('pin_navigation.py','PinNavigation','rotation_clear')(r))
                r.motion_allowed.assert_called_once_with(0,ceiling,r.pose)

    def test_angular_only_change_changes_settings_identity(self):
        source=(TOOLS/'motion_settings.py').read_text(encoding='utf-8')
        low={};high={}
        exec(compile(source.replace('MAX_ANGULAR_SPEED = 0.50','MAX_ANGULAR_SPEED = 0.15'),'motion_settings.py','exec'),low)
        exec(compile(source,'motion_settings.py','exec'),high)
        self.assertNotEqual(low['MOTION_SETTINGS_ID'],high['MOTION_SETTINGS_ID'])
        a=dict(low['SETTINGS']);b=dict(high['SETTINGS'])
        self.assertEqual(a.pop('max_angular_speed_rad_s'),.15)
        self.assertEqual(b.pop('max_angular_speed_rad_s'),.5)
        self.assertEqual(a,b)
        r=NS(map=object(),map_at=100.,guard={'policy_version':policy.POLICY_VERSION,
             'motion_settings_id':low['MOTION_SETTINGS_ID']},guard_at=100.)
        with self.assertRaisesRegex(ValueError,'設定が一致'):
            callback('pin_navigation.py','PinNavigation','ready')(r)

if __name__=='__main__':unittest.main(verbosity=2)
