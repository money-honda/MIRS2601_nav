import math
from front_obstacle_logic import front_clear,StopGate
pose={'x':0,'y':0,'a':0}
ranges=[3.]*181
assert front_clear(ranges,-math.pi/2,math.pi/180,.1,20,pose)[0]
ranges[90]=.5
assert not front_clear(ranges,-math.pi/2,math.pi/180,.1,20,pose)[0]
ranges[90]=3.; ranges[0]=.2 # Side return outside forward sector.
assert front_clear(ranges,-math.pi/2,math.pi/180,.1,20,pose)[0]
assert not front_clear([float('nan')]*181,-math.pi/2,math.pi/180,.1,20,pose)[0]
pose['a']=math.pi; ranges=[3.]*361; ranges[0]=.5
assert not front_clear(ranges,-math.pi,math.pi/180,.1,20,pose)[0] # Rear-facing LiDAR orientation.
g=StopGate(); assert g.decide(True,True,True,True,True,now=0)[0]
assert not g.decide(False,True,True,True,True,now=1)[0]
assert not g.latched
assert not g.decide(True,True,True,True,True,now=2)[0]
assert not g.decide(True,True,True,True,True,now=2.49)[0]
assert g.decide(True,True,True,True,True,now=2.5)[0]
assert not g.reset(True,True,False,True)
assert g.reset(True,True,True,True)
assert not g.decide(True,False,True,True,True)[0]
g=StopGate(); assert not g.decide(True,True,False,True,False)[0]
g=StopGate(); assert not g.decide(True,True,True,False,True)[0]
g=StopGate(); assert not g.decide(False,True,True,True,True,scan_valid=False)[0] and g.latched
print('PASS: obstacle stop/automatic resume after .5s, fault latch, sensing geometry, invalid/stale scan, reset and command timeout')
