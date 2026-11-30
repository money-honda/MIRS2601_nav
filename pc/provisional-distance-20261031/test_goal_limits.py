"""Exercise the actual policy/planner without editing user settings or ROS."""
import importlib,math,sys,types,unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parent
TOOLS=ROOT/'candidate/tools'
sys.path.insert(0,str(TOOLS))

def load_mode(stop,encoders):
    for name in ('navigation_policy','pin_nav_core','motion_settings','encoder_runtime'):
        sys.modules.pop(name,None)
    settings=types.ModuleType('motion_settings')
    source=(TOOLS/'motion_settings.py').read_text(encoding='utf-8')
    source=source.replace('OBSTACLE_STOP_ENABLED = True',f'OBSTACLE_STOP_ENABLED = {stop}')
    source=source.replace('OBSTACLE_STOP_ENABLED = False',f'OBSTACLE_STOP_ENABLED = {stop}')
    exec(compile(source,'motion_settings.py','exec'),settings.__dict__)
    sys.modules['motion_settings']=settings
    runtime=types.ModuleType('encoder_runtime')
    runtime.USE_ENCODERS=encoders;runtime.MOTOR_CONTROL='pid' if encoders else 'open_loop'
    sys.modules['encoder_runtime']=runtime
    return importlib.import_module('navigation_policy'),importlib.import_module('pin_nav_core')

INFO={'width':160,'height':160,'resolution':.05,
      'origin':{'position':{'x':-4.,'y':-4.},'orientation':{'z':0.,'w':1.}}}

class GoalLimits(unittest.TestCase):
    def test_all_four_modes(self):
        for stop,encoders,goal,path,seconds in ((True,False,1.,5.,20.),(False,False,20.,20.,230.),
                                               (True,True,25.,75.,1200.),(False,True,20.,75.,1200.)):
            with self.subTest(stop=stop,encoders=encoders):
                policy,_=load_mode(stop,encoders)
                self.assertEqual((policy.MAX_GOAL_DISTANCE,policy.MAX_PATH_LENGTH,policy.MAX_GOAL_TIME),(goal,path,seconds))
                self.assertEqual(policy.STALL_TIMEOUT,120. if encoders else 8.)
                self.assertFalse(policy.REVERSE_ENABLED)
                self.assertEqual(policy.POLICY_VERSION,15)
                self.assertEqual((policy.MIN_LINEAR_SPEED,policy.MAX_LINEAR_SPEED,policy.MAX_ANGULAR_SPEED),(.20,.30,.5))

    def test_off_boundaries_and_map_padding(self):
        for encoders in (False,True):
            policy,core=load_mode(False,encoders)
            for goal in ((19.99,0.),(20.,0.),(-20.,0.),(12.,16.)):
                with self.subTest(encoders=encoders,goal=goal):
                    # Occupied sensed map remains occupied; the OFF planning grid alone ignores it.
                    data=[100]*(160*160)
                    grid=core.Grid(INFO,data,planning_bounds=core.planning_bounds((0.,0.),goal,margin=5.))
                    self.assertEqual(grid.plan((0.,0.),goal),[[0.,0.],list(goal)])
                    self.assertEqual(data,[100]*(160*160))
                    self.assertFalse(grid.known_free.any())
                    self.assertTrue(grid.unknown.any())
                    self.assertTrue(grid.ignore_obstacles)
            grid=core.Grid(INFO,[0]*(160*160))
            for goal in ((20.01,0.),(0.,-20.01),(16.,16.)):
                with self.assertRaisesRegex(ValueError,'20m'):grid.plan((0.,0.),goal)
            self.assertGreaterEqual(policy.MAX_GOAL_TIME,20./policy.MIN_LINEAR_SPEED+30.)

    def test_on_boundaries_and_obstacles(self):
        for encoders,limit in ((False,1.),(True,25.)):
            policy,core=load_mode(True,encoders)
            goal=(limit,0.)
            grid=core.Grid(INFO,[0]*(160*160),planning_bounds=core.planning_bounds((0.,0.),goal,margin=5.))
            self.assertEqual(grid.plan((0.,0.),goal),[[0.,0.],list(goal)])
            with self.assertRaisesRegex(ValueError,f'{limit:g}m'):grid.plan((0.,0.),(limit+.01,0.))
            blocked=core.Grid(INFO,[100]*(160*160))
            with self.assertRaisesRegex(ValueError,'旋回'):blocked.plan((0.,0.),(.5,0.))
            self.assertFalse(grid.ignore_obstacles)

    def test_distance_relative_to_current_position(self):
        _,core=load_mode(False,False)
        start=(120.,-50.);goal=(132.,-34.)
        grid=core.Grid(INFO,[0]*(160*160),planning_bounds=core.planning_bounds(start,goal,margin=5.))
        self.assertEqual(grid.plan(start,goal),[list(start),list(goal)])
        with self.assertRaisesRegex(ValueError,'20m'):grid.plan(start,(140.01,-50.))

    def test_nonfinite_inputs_rejected(self):
        _,core=load_mode(False,False)
        grid=core.Grid(INFO,[0]*(160*160))
        for value in (math.inf,-math.inf,math.nan):
            with self.assertRaises(ValueError):grid.plan((0.,0.),(value,0.))

if __name__=='__main__':unittest.main(verbosity=2)
