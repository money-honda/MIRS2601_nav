import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from person_approach.person_target import Configuration
from camera_distance import measure
from front_obstacle_logic import front_clear

C=Configuration(camera_x_m=.255,camera_y_m=-.005)
N=1080;A=-math.pi;I=2*math.pi/N;L={'x':0.,'y':0.,'a':0.}


def scene(left=1.5,right=1.5,post=False):
    values=[]
    for i in range(N):
        a=A+i*I;d=10.
        if abs(a)<.16:
            x=left if a>=0 else right;d=x/math.cos(a)
        if post and .4<a<.5:d=.25
        values.append(d)
    return values


class Tests(unittest.TestCase):
    def range(self,rays,**kwargs):
        return measure(rays,A,I,.05,20.,L,C,[160,0,480,480],kwargs.pop('predicted',1.5),**kwargs)

    def test_plain_surface_ranges_without_leg_pair_or_shape(self):
        result=self.range(scene());self.assertAlmostEqual(result['distance_m'],1.5,delta=.03)
        self.assertGreater(result['points'],3)

    def test_missing_ranges_and_far_background_cannot_be_person_distance(self):
        for rays in [[float('nan')]*N,[float('inf')]*N,[10.]*N]:
            with self.assertRaises(ValueError):self.range(rays)

    def test_two_competing_depths_are_rejected(self):
        with self.assertRaises(ValueError):self.range(scene(1.32,1.65))

    def test_temporal_jump_rejected(self):
        with self.assertRaises(ValueError):self.range(scene(2.,2.),predicted=2.,previous=1.5,dt=.05)

    def test_near_structure_stays_in_independent_obstacle_guard(self):
        rays=scene(post=True);self.assertGreater(self.range(rays)['distance_m'],1.)
        self.assertFalse(front_clear(rays,A,I,.05,20.,L)[0])

    def test_body_rectangle_is_required(self):
        with self.assertRaises(ValueError):measure(scene(),A,I,.05,20.,L,C,None,1.5)

if __name__=='__main__':unittest.main(verbosity=2)
