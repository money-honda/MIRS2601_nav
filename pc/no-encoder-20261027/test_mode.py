import ast,json,math,sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
ROOT=Path(__file__).resolve().parent
TOOLS=ROOT/'candidate/tools'
sys.path.insert(0,str(TOOLS))
sys.path.append('/home/mirs2601/mirs260x_migration/tools')
from encoder_runtime import validate,USE_ENCODERS
from lidar_stationary_check import scan_difference,diagnostics_stopped
import navigation_policy as policy
from front_obstacle_logic import StopGate
from robot_geometry import GEOMETRY,motion_clear

class Twist:
    def __init__(self):self.linear=NS(x=0.);self.angular=NS(z=0.)
class Publisher:
    def __init__(self):self.values=[]
    def publish(self,msg):self.values.append(msg)
def callback(name):
    cls=next(n for n in ast.parse((TOOLS/'front_obstacle_stop.py').read_text(encoding='utf-8')).body if isinstance(n,ast.ClassDef))
    fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name==name)
    scope=dict(vars(policy));scope.update(time=NS(monotonic=lambda:100.),math=math,json=json,Twist=Twist,String=NS,
        GEOMETRY=GEOMETRY,motion_clear=motion_clear,TransformException=RuntimeError)
    exec(compile(ast.Module(body=[fn],type_ignores=[]),'guard','exec'),scope)
    return scope[name]
def robot(v,w):
    command=Twist();command.linear.x=v;command.angular.z=w
    r=NS(command=command,command_at=100.,pending=None,scan_at=100.,clear=True,reason='clear',nearest=None,
        points=[],healthy=True,live=NS(healthy=True,points=[],direction_clear=lambda *a,**k:(True,'clear'),observed=lambda *a,**k:True),
        output=Publisher(),status=Publisher(),gate=StopGate(),known_free=lambda *a:True,
        firmware_mode_ok=True,firmware_mode_at=100.,fresh=lambda:True,endpoints=lambda:True)
    r.moving=lambda:abs(v)+abs(w)>0
    return r

class ModeTests(unittest.TestCase):
    def test_reversible_config_and_limits(self):
        self.assertEqual(validate({'use_encoders':True,'motor_control':'pid'}),(True,'pid'))
        for cfg in ({'use_encoders':False,'motor_control':'pid'},{'use_encoders':0,'motor_control':'open_loop'}):
            with self.assertRaises(ValueError):validate(cfg)
        self.assertFalse(USE_ENCODERS);self.assertFalse(policy.REVERSE_ENABLED)
        self.assertEqual(policy.MAX_LINEAR_SPEED,.1);self.assertEqual(policy.MAX_GOAL_DISTANCE,1.)
        self.assertEqual(policy.MAX_GOAL_TIME,20.);self.assertEqual(policy.STALL_TIMEOUT,8.)
    def test_stationary_rejects_missing_motion_and_nan(self):
        self.assertEqual(scan_difference([1.]*200,[1.001]*200),.0009999999999998899)
        self.assertGreater(scan_difference([1.]*200,[1.02]*200),.01)
        self.assertIsNone(scan_difference([math.nan]*200,[1.]*200))
        self.assertIsNone(scan_difference([1.]*99,[1.]*99))
        rows=[(i,[0.]*13) for i in range(20)]
        self.assertTrue(diagnostics_stopped(rows));self.assertFalse(diagnostics_stopped(rows[:19]))
        for index in (3,4,6,7,8,9,12):
            bad=[(i,list(v)) for i,v in rows];bad[-1][1][index]=math.nan
            self.assertFalse(diagnostics_stopped(bad))
        self.assertFalse(diagnostics_stopped([(i,[0.]*12) for i in range(20)]))
    def test_firmware_handshake_blocks_old_wrong_or_stale(self):
        for data in ([0.]*12,[0.]*12+[1.],[0.]*12+[math.nan]):
            r=robot(.1,.3);callback('on_firmware_mode')(r,NS(data=data));callback('tick')(r)
            self.assertEqual((r.output.values[-1].linear.x,r.output.values[-1].angular.z),(0.,0.))
        r=robot(.1,.3);r.firmware_mode_at=99.;callback('tick')(r)
        self.assertEqual(r.output.values[-1].linear.x,0.)
    def test_clear_forward_rotation_and_reverse(self):
        for v,w in ((.1,0.),(0.,.3),(0.,-.3)):
            r=robot(v,w);callback('tick')(r)
            self.assertEqual((r.output.values[-1].linear.x,r.output.values[-1].angular.z),(v,w))
        r=robot(-.1,.3);callback('tick')(r)
        self.assertEqual((r.output.values[-1].linear.x,r.output.values[-1].angular.z),(0.,0.))
        self.assertEqual(json.loads(r.status.values[-1].data)['motion_reason'],'reverse_disabled')
    def test_obstacle_sensor_and_command_faults_still_stop(self):
        for fault in ('obstacle','scan','endpoint','command'):
            r=robot(.1,.3)
            if fault=='obstacle':r.points=[(-.2,.4)]
            if fault=='scan':r.fresh=lambda:False
            if fault=='endpoint':r.endpoints=lambda:False
            if fault=='command':r.command_at=99.
            callback('tick')(r)
            self.assertEqual((r.output.values[-1].linear.x,r.output.values[-1].angular.z),(0.,0.))
    def test_mapping_and_reset_do_not_consume_encoders(self):
        source=(TOOLS/'lidar_reference_frame.py').read_text(encoding='utf-8')
        self.assertNotIn('create_subscription',source);self.assertNotIn('cmd_vel',source)
        import reset_map
        from unittest.mock import patch
        with patch('lidar_stationary_check.wait_lidar_stationary',return_value={'ok':True}) as check:
            self.assertEqual(reset_map.wait_idle(),{'ok':True});check.assert_called_once()
    def test_unrelated_safety_methods_preserved(self):
        def functions(path,cls):
            tree=ast.parse(path.read_text(encoding='utf-8'))
            return {n.name:ast.dump(n) for c in tree.body if isinstance(c,ast.ClassDef) and c.name==cls for n in c.body if isinstance(n,ast.FunctionDef)}
        for file,cls,changed in [('pin_navigation.py','PinNavigation',{'__init__','on_diag','ready','preview','tick','dispatch'}),('front_obstacle_stop.py','FrontStop',{'__init__','tick','on_firmware_mode'})]:
            old=functions(ROOT/'before/tools'/file,cls);new=functions(TOOLS/file,cls)
            for name in old.keys()-changed:self.assertEqual(old[name],new[name],name)

if __name__=='__main__':unittest.main(verbosity=2)
