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

// A wall-aligned raster keeps its exact cells inside a display-axis-aligned unknown frame.
for(const a of [-Math.PI/4,-.25,0,.37,Math.PI/4])for(const originAngle of [0,.18]){
  context.info={width:80,height:40,resolution:.05,origin:{position:{x:-2,y:.7},orientation:{x:0,y:0,z:Math.sin(originAngle/2),w:Math.cos(originAngle/2)}}};
  context.angle=a;
  assert(vm.runInContext(`(()=>{
    const f=mapDisplayFrame(info,angle),o=info.origin.position,q=info.origin.orientation;
    const yaw=2*Math.atan2(q.z,q.w),centre=rotatePoint(info.width*info.resolution/2,info.height*info.resolution/2,yaw);
    if(Math.hypot(f.centre.x-o.x-centre.x,f.centre.y-o.y-centre.y)>1e-9)return false;
    const v={x:f.centre.x+.3,y:f.centre.y-.1,ppm:70},box={width:900,height:600};
    const rect=mapFramePixels(f,v,2.5,box,angle),c=rotatePoint(v.x,v.y,angle),ppm=v.ppm*2.5;
    if(rect.width<=0||rect.height<=0)return false;
    for(const [x,y] of [[0,0],[4,0],[4,2],[0,2]]){
      const p=rotatePoint(x,y,yaw),d=rotatePoint(p.x+o.x,p.y+o.y,angle);
      if(d.x<f.minX-1e-9||d.x>f.maxX+1e-9||d.y<f.minY-1e-9||d.y>f.maxY+1e-9)return false;
      const px=box.width/2+(d.x-c.x)*ppm,py=box.height/2-(d.y-c.y)*ppm;
      if(px<rect.x-1e-9||px>rect.x+rect.width+1e-9||py<rect.y-1e-9||py>rect.y+rect.height+1e-9)return false;
    }
    return true;
  })()`,context),'Display frame clipped or shifted original raster');
}
console.log('PASS: axis-aligned whole-map frame encloses original cells at every wall/origin angle and preserves pan/zoom');
