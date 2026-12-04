from map_clear_evidence import ClearEvidence
f=ClearEvidence(); f.configure(20,5,1,0,0)
data=[-1]*100; data[2*20+5]=100
pose={'x':.5,'y':2.5,'a':0}
def observe(t,d=10): f.observe(data,pose,[d],0,0,.1,20,t)
for i in range(20): observe(i*.5)
assert f.apply(data)[45]==100 # Not yet 10 seconds.
observe(10); assert f.apply(data)[45]==0
observe(10.5,5); assert f.apply(data)[45]==100 # Return restored.
observe(11); observe(15) # A gap resets the evidence timer.
assert f.apply(data)[45]==100
for i in range(1,20): observe(15+i*.5)
assert f.apply(data)[45]==100
observe(25); assert f.apply(data)[45]==0
f.configure(21,5,1,0,0); assert not f.cleared
f.configure(20,5,1,0,0)
f.observe(data,pose,[float('inf')],0,0,.1,20,30)
assert not f.evidence # Missing returns cannot clear the map.
print('PASS: ten-second evidence, hit restore, observation gap, geometry reset, missing returns')
