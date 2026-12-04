/* Pure view geometry. Map/pose/navigation remain in their original ROS frame. */
const rotatePoint=(x,y,a)=>({x:Math.cos(a)*x-Math.sin(a)*y,y:Math.sin(a)*x+Math.cos(a)*y});
const axisAngle=a=>((a+Math.PI/4)%(Math.PI/2)+Math.PI/2)%(Math.PI/2)-Math.PI/4;

function mapDisplayFrame(info,angle){
  const o=info.origin.position,q=info.origin.orientation;
  const originAngle=q?Math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)):0;
  const width=info.width*info.resolution,height=info.height*info.resolution;
  const toMap=(x,y)=>{const p=rotatePoint(x,y,originAngle);return{x:o.x+p.x,y:o.y+p.y}};
  const corners=[[0,0],[width,0],[width,height],[0,height]].map(([x,y])=>{const p=toMap(x,y);return rotatePoint(p.x,p.y,angle)});
  const minX=Math.min(...corners.map(p=>p.x)),maxX=Math.max(...corners.map(p=>p.x));
  const minY=Math.min(...corners.map(p=>p.y)),maxY=Math.max(...corners.map(p=>p.y));
  return {minX,maxX,minY,maxY,width:maxX-minX,height:maxY-minY,
    centre:rotatePoint((minX+maxX)/2,(minY+maxY)/2,-angle),topLeft:toMap(0,height),originAngle};
}

function mapFramePixels(frame,view,zoom,box,angle){
  const centre=rotatePoint(view.x,view.y,angle),ppm=view.ppm*zoom;
  return {x:box.width/2+(frame.minX-centre.x)*ppm,y:box.height/2-(frame.maxY-centre.y)*ppm,
    width:frame.width*ppm,height:frame.height*ppm};
}

function detectWallRotation(points){
  if(!Array.isArray(points)||points.length<24)return null;
  const lines=[];
  for(const count of [24,48,96])for(let first=0;first+count<=points.length;first+=8){
    const p=points.slice(first,first+count);if(p.some(v=>!Number.isFinite(v[0])||!Number.isFinite(v[1])))continue;
    if(p.some((v,i)=>i&&Math.hypot(v[0]-p[i-1][0],v[1]-p[i-1][1])>.3))continue;
    const x=p.reduce((s,v)=>s+v[0],0)/count,y=p.reduce((s,v)=>s+v[1],0)/count;
    let xx=0,xy=0,yy=0;
    for(const v of p){const dx=v[0]-x,dy=v[1]-y;xx+=dx*dx;xy+=dx*dy;yy+=dy*dy}
    const a=.5*Math.atan2(2*xy,xx-yy),c=Math.cos(a),s=Math.sin(a);
    const projections=p.map(v=>c*(v[0]-x)+s*(v[1]-y));
    const length=Math.max(...projections)-Math.min(...projections);
    if(length<1.0)continue;
    const inliers=p.filter(v=>Math.abs(-s*(v[0]-x)+c*(v[1]-y))<=.035).length;
    if(inliers/count<.9)continue;
    lines.push({angle:axisAngle(-a),weight:length*count,length});
  }
  if(!lines.length)return null;
  const diff=(a,b)=>Math.abs(axisAngle(a-b));
  let best=null;
  for(const candidate of lines){
    const group=lines.filter(v=>diff(v.angle,candidate.angle)<Math.PI/60);
    const weight=group.reduce((s,v)=>s+v.weight,0);
    if(!best||weight>best.weight)best={weight,group};
  }
  if(best.weight/lines.reduce((s,v)=>s+v.weight,0)<.65)return null;
  const a=Math.atan2(best.group.reduce((s,v)=>s+Math.sin(v.angle*4)*v.weight,0),best.group.reduce((s,v)=>s+Math.cos(v.angle*4)*v.weight,0))/4;
  return {angle:a,length:Math.max(...best.group.map(v=>v.length))};
}

class WallAlignment{
  constructor(){this.reset(null)}
  reset(session){
    this.session=session;this.angle=0;this.locked=false;this.candidate=null;this.count=0;this.stamp=null;this.initial=null;this.moved=false;
    if(session&&session!=='legacy'&&typeof localStorage!=='undefined')try{
      const saved=JSON.parse(localStorage.getItem('mirs-wall-alignment'));
      if(saved?.session===session&&Number.isFinite(saved.angle)&&Math.abs(saved.angle)<=Math.PI/4){this.angle=saved.angle;this.locked=true}
    }catch{}
  }
  observe(state,active){
    const stamp=state?.map?.info?.map_load_time;
    const session=stamp&&(stamp.sec||stamp.nanosec)?`${stamp.sec}:${stamp.nanosec}`:'legacy';
    if(this.session!==session){this.reset(session);if(this.locked)return true}
    if(this.locked||this.moved||active)return false;
    const scan=state.scan_in_map,p=scan?.robot_pose;
    if(!p||!scan.points?.length||Date.now()/1000-state.scan_in_map_received_at>2)return false;
    if(!this.initial)this.initial={...p};
    if(Math.hypot(p.x-this.initial.x,p.y-this.initial.y)>.05||Math.abs(Math.atan2(Math.sin(p.a-this.initial.a),Math.cos(p.a-this.initial.a)))>.04){this.moved=true;return false}
    const id=JSON.stringify(scan.header?.stamp??state.scan_in_map_received_at);
    if(id===this.stamp)return false;this.stamp=id;
    const result=detectWallRotation(scan.points);
    if(!result){this.count=0;return false}
    if(this.candidate===null||Math.abs(axisAngle(result.angle-this.candidate))>Math.PI/90){this.candidate=result.angle;this.count=1;return false}
    this.count++;
    if(this.count<3)return false;
    this.angle=result.angle;this.locked=true;
    if(session!=='legacy'&&typeof localStorage!=='undefined')try{localStorage.setItem('mirs-wall-alignment',JSON.stringify({session,angle:this.angle}))}catch{}
    return true;
  }
}
