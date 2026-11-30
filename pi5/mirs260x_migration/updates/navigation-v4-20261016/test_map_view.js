const fs=require('fs'),vm=require('vm'),assert=require('assert');
const context=vm.createContext({console,Math,Date});
vm.runInContext(fs.readFileSync(__dirname+'/map_view.js','utf8'),context);
function detect(points){context.points=points;return vm.runInContext('detectWallRotation(points)',context)}
function wall(angle,n=120){return Array.from({length:n},(_,i)=>{const x=-2+4*i/(n-1),y=2+.008*Math.sin(i*1.7);return [Math.cos(angle)*x-Math.sin(angle)*y,Math.sin(angle)*x+Math.cos(angle)*y]})}
for(const deg of [-40,-17,0,23,44,89,103]){
  const a=deg*Math.PI/180,result=detect(wall(a));assert(result,`No line for ${deg}`);
  context.result=result;context.a=a;
  assert(vm.runInContext('Math.abs(axisAngle(result.angle+a))<Math.PI/180',context),`Wrong line rotation ${deg}`);
}
const arc=Array.from({length:180},(_,i)=>[2*Math.cos(i*.035),2*Math.sin(i*.035)]);
assert.equal(detect(arc),null,'Curved wall was straightened');
assert.equal(detect([[0,0],[.1,.1]]),null,'Short return was accepted');
context.fixture={map:{info:{map_load_time:{sec:123,nanosec:0}}},scan_in_map:{points:wall(.25),robot_pose:{x:0,y:0,a:1.57},header:{stamp:{sec:1}}},scan_in_map_received_at:Date.now()/1000};
vm.runInContext('alignment=new WallAlignment();alignment.observe(fixture,false)',context);
vm.runInContext('fixture.scan_in_map.header.stamp.sec=2;alignment.observe(fixture,false)',context);
assert.equal(vm.runInContext('alignment.locked',context),false);
vm.runInContext('fixture.scan_in_map.header.stamp.sec=3;alignment.observe(fixture,false)',context);
assert.equal(vm.runInContext('alignment.locked',context),true);
const angle=vm.runInContext('alignment.angle',context);
context.fixture.scan_in_map.points=wall(.7);context.fixture.scan_in_map.robot_pose.a=2.;
vm.runInContext('alignment.observe(fixture,false)',context);
assert.equal(vm.runInContext('alignment.angle',context),angle,'Map kept rotating with robot');
vm.runInContext('fixture.map.info.map_load_time.sec=124;alignment.observe(fixture,false)',context);
assert.equal(vm.runInContext('alignment.locked',context),false,'New map did not reset alignment');
vm.runInContext('fixture.scan_in_map.robot_pose.x=.1;alignment.observe(fixture,false)',context);
assert.equal(vm.runInContext('alignment.moved',context),true,'Moved robot could change initial axes');
console.log('PASS: straight wall alignment, orthogonal wrap, curved/short rejection, three-scan lock, fixed axes during motion, map reset');
