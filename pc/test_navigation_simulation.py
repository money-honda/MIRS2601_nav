"""Exercise the actual ROS controller's control() with deterministic sensor I/O.

No rclpy.init, sockets, DDS participants, command topics, or physical robot.
"""
import math,unittest
from unittest.mock import patch
import numpy as np
import pin_navigation as implementation
from pin_navigation import PinNavigation
from live_scan_safety import LiveScan
from robot_geometry import motion_clear
from front_obstacle_logic import StopGate
from pin_nav_core import Grid,choose_direction


class Publisher:
    def __init__(self):self.v=self.w=0.
    def publish(self,msg):self.v=msg.linear.x;self.w=msg.angular.z
    def get_subscription_count(self):return 1


class SimNavigation(PinNavigation):
    def __init__(self,obstacle=True,unknown=True):
        # Deliberately do not construct a ROS Node or create any publishers.
        self.now=100.;self.x=self.y=self.a=0.;self.obstacle=obstacle;self.sensor=True;self.obstacle_x=.85
        self.publisher=Publisher();self.finish_at=None;self.started=self.now;self.heartbeat_at=self.now
        self.seq=0;self.run_id='sim';self.lease='sim';self.plan=None;self.index=1;self.goal=[2.,0.]
        self.path=[[0.,0.],self.goal];self.previous_pose={'x':0.,'y':0.,'a':0.}
        self.progress_pose=dict(self.previous_pose);self.progress_at=self.now;self.wait_at=None;self.path_wait_at=None
        self.state='moving';self.message='';self.distance=None;self.guard={'reason':'clear','scan_reason':'clear'}
        self.data=np.full(40000,-1 if unknown else 0)
        self.info={'width':200,'height':200,'resolution':.05,'origin':{'position':{'x':-5.,'y':-5.},'orientation':{'z':0.,'w':1.}}}
        self.gate=StopGate();self.max_y=0.;self.minimum_clearance=math.inf;self.speeds=[]

    def count_publishers(self,topic):return 1

    def ready(self):
        values=[]
        for i in range(720):
            angle=-math.pi+i*math.pi/360+self.a;dx,dy=math.cos(angle),math.sin(angle)
            walls=[]
            if abs(dx)>1e-9:walls.append(((5. if dx>0 else -5.)-self.x)/dx)
            if abs(dy)>1e-9:walls.append(((5. if dy>0 else -5.)-self.y)/dy)
            distance=min(d for d in walls if d>0)
            if self.obstacle:
                ox,oy=self.obstacle_x-self.x,-self.y;along=ox*dx+oy*dy;disc=.10**2-(ox*ox+oy*oy-along*along)
                if disc>=0 and along>0:
                    near=along-math.sqrt(disc)
                    if near>0:distance=min(distance,near)
            values.append(distance if self.sensor else float('nan'))
        self.live=LiveScan(values,-math.pi,math.pi/360,.05,20,{'x':0.,'y':0.,'a':0.})
        if not self.live.healthy:raise ValueError('LiDAR data missing')
        pose={'x':self.x,'y':self.y,'a':self.a}
        self.grid=Grid(self.info,self.data,obstacles=self.live.world_points(pose))
        return pose

    def step(self,heartbeat=True):
        if heartbeat:self.heartbeat_at=self.now
        with patch.object(implementation.time,'monotonic',return_value=self.now):
            try:self.control()
            except Exception as error:self.finish('error',str(error))
        v,w=self.publisher.v,self.publisher.w
        self.speeds.append(v)
        allowed,_=self.gate.decide(motion_clear(self.live.points,v,w)[0],True,True,True,abs(v)+abs(w)>0,now=self.now)
        if allowed:
            self.x+=v*math.cos(self.a)*.1;self.y+=v*math.sin(self.a)*.1;self.a+=w*.1
        self.now+=.1;self.max_y=max(self.max_y,abs(self.y))
        # Distance from the real square body to the circular obstacle.
        if self.obstacle:
            dx,dy=self.obstacle_x-self.x,-self.y;c,s=math.cos(self.a),math.sin(self.a)
            bx,by=c*dx+s*dy,-s*dx+c*dy
            clearance=math.hypot(max(0,abs(bx)-.25),max(0,abs(by)-.25))-.1
            self.minimum_clearance=min(self.minimum_clearance,clearance)


class ControllerSimulation(unittest.TestCase):
    def reverse_robot(self,distance=.4):
        robot=SimNavigation(obstacle=False);robot.goal=[-distance,0.];robot.path=[[0.,0.],robot.goal]
        robot.travel_direction=choose_direction({'x':0.,'y':0.,'a':0.},robot.path)
        robot.reverse_travelled=0.;robot.arrival_tolerance=.05
        return robot

    def test_short_reverse_arrives_without_half_turn(self):
        for distance in (.2,.4,.5):
            robot=self.reverse_robot(distance)
            for _ in range(250):
                robot.step()
                if robot.state in ('arrived','error'):break
            self.assertEqual(robot.state,'arrived',(distance,robot.message,robot.x))
            self.assertLessEqual(abs(robot.x+distance),.051)
            self.assertLess(abs(robot.a),.02)
            self.assertTrue(any(v<-.01 for v in robot.speeds))
            self.assertTrue(all(-.100001<=v<=0. for v in robot.speeds))

    def test_reverse_blocked_then_resumes_same_goal(self):
        robot=self.reverse_robot()
        for _ in range(20):robot.step()
        robot.obstacle_x=robot.x-.59;robot.obstacle=True
        before=robot.x
        for _ in range(20):robot.step()
        self.assertEqual(robot.publisher.v,0.);self.assertAlmostEqual(robot.x,before)
        self.assertEqual(robot.state,'waiting_obstacle')
        robot.obstacle=False
        for _ in range(200):
            robot.step()
            if robot.state in ('arrived','error'):break
        self.assertEqual(robot.state,'arrived',robot.message)

    def test_long_goal_does_not_switch_to_reverse_in_last_metre(self):
        robot=SimNavigation(obstacle=False);robot.goal=[-.6,0.];robot.path=[[0.,0.],robot.goal]
        robot.travel_direction=choose_direction({'x':0.,'y':0.,'a':0.},robot.path)
        for _ in range(15):robot.step()
        self.assertEqual(robot.travel_direction,1);self.assertEqual(min(robot.speeds),0.)

    def test_cleared_obstacle_rejoins_direct_goal_line(self):
        robot=SimNavigation();robot.started=98.
        robot.step()
        self.assertGreater(len(robot.path),2)
        robot.obstacle=False;robot.step()
        self.assertEqual(len(robot.path),2)
        self.assertEqual(robot.path[-1],robot.goal)
        for _ in range(600):
            robot.step()
            if robot.state in ('arrived','error'):break
        self.assertEqual(robot.state,'arrived',robot.message)

    def test_open_route_accelerates_straight_and_slows_near_goal(self):
        robot=SimNavigation(obstacle=False);robot.goal=[3.5,0.];robot.path=[[0.,0.],robot.goal]
        near=[]
        for _ in range(400):
            robot.step()
            if 3.5-robot.x<.8:near.append(robot.publisher.v)
            if robot.state in ('arrived','error'):break
        self.assertEqual(robot.state,'arrived',robot.message)
        self.assertAlmostEqual(max(robot.speeds),.30)
        self.assertLess(robot.max_y,.001);self.assertLess(abs(robot.a),.001)
        self.assertTrue(near);self.assertLessEqual(max(near),.10)
        self.assertTrue(all(b-a<=.010001 for a,b in zip(robot.speeds,robot.speeds[1:])))

    def test_obstacle_at_1_8m_causes_early_detour_and_arrival(self):
        robot=SimNavigation();robot.obstacle_x=1.9;robot.goal=[3.5,0.];robot.path=[[0.,0.],robot.goal]
        turned_at=None
        for _ in range(1700):
            robot.step()
            if abs(robot.publisher.w)>.05 and turned_at is None:turned_at=robot.x
            if robot.state in ('arrived','error'):break
        self.assertIsNotNone(turned_at);self.assertLess(turned_at,.1)
        self.assertEqual(robot.state,'arrived',(robot.message,robot.x,robot.y,robot.path))
        self.assertGreater(robot.max_y,.35);self.assertGreater(robot.minimum_clearance,.025)
        self.assertLessEqual(max(robot.speeds),.3)

    def test_unknown_and_known_maps_detour_then_arrive(self):
        for unknown in (True,False):
            robot=SimNavigation(unknown=unknown)
            for _ in range(1700):
                robot.step()
                if robot.state in ('arrived','error'):break
            self.assertEqual(robot.state,'arrived',(unknown,robot.message,robot.x,robot.y,robot.a,robot.path))
            self.assertGreater(robot.max_y,.35)
            self.assertGreater(robot.minimum_clearance,.025)
            self.assertLessEqual(math.hypot(robot.x-2,robot.y),.13)
            self.assertEqual(robot.publisher.v,0.)

    def test_heartbeat_timeout_stops(self):
        robot=SimNavigation(obstacle=False)
        for _ in range(40):
            robot.step(heartbeat=False)
            if robot.state=='error':break
        self.assertEqual(robot.state,'error');self.assertIn('接続',robot.message)
        self.assertEqual(robot.publisher.v,0.)

    def test_scan_loss_stops(self):
        robot=SimNavigation(obstacle=False)
        for _ in range(15):robot.step()
        robot.sensor=False;robot.step()
        self.assertEqual(robot.state,'error');self.assertEqual(robot.publisher.v,0.)


if __name__=='__main__':unittest.main()
