
document.querySelector('#area').insertAdjacentHTML('beforebegin',`<section id="goal-panel" aria-label="目的地への移動"><p>地図をクリックして目的地にピンを置き、経路を確認して「移動開始」を押してください。</p><label>X <input id="goal-x" type="number" step="0.1" aria-label="目的地のX座標（メートル）">m</label><label>Y <input id="goal-y" type="number" step="0.1" aria-label="目的地のY座標（メートル）">m</label><button id="preview">経路を確認</button><button id="start" disabled>移動開始</button><button id="stop">停止</button><p id="goal-message" role="status" aria-live="polite">地図上で目的地を選んでください。機体50cm四方＋周囲の余裕を考慮します。</p></section>`);


const canvas=document.querySelector('canvas'),ctx=canvas.getContext('2d'),status=document.querySelector('#status');let state=null,zoom=1,grid=null,gridTime=null,view=null,worldToPixel=null,pixelToWorld=null;
let selected=null,planned=null,planTime=0,busy=false,requestVersion=0,lease=null,heartbeatBusy=false,apiToken=null,sawActive=false;
canvas.tabIndex=0;canvas.setAttribute('aria-description','クリックで目的地を選択。座標の入力からも指定できます。');
const goalMessage=document.querySelector('#goal-message'),startButton=document.querySelector('#start');
async function api(op,body){if(!apiToken){const response=await fetch('/api/session',{cache:'no-store'});apiToken=(await response.json()).token}const response=await fetch('/api/nav/'+op,{method:'POST',headers:{'Content-Type':'application/json','X-MIRS-Token':apiToken},body:JSON.stringify(body),signal:AbortSignal.timeout(10000)});const result=await response.json();if(!response.ok||result.ok===false)throw Error(result.error||'操作を受け付けられません');return result}
function navReady(){const n=state?.navigation;return n&&n.state!=='offline'&&n.map_fresh&&n.guard_fresh&&Date.now()/1000-state.received_at<2}
function updateButtons(){const active=state?.navigation?.active||!!lease;startButton.disabled=busy||active||!planned||!navReady()||Date.now()-planTime>30000;document.querySelector('#preview').disabled=busy||active||!navReady()}
async function selectGoal(x,y){if(state?.navigation?.active||lease)return;selected={x,y};planned=null;document.querySelector('#goal-x').value=x.toFixed(2);document.querySelector('#goal-y').value=y.toFixed(2);const version=++requestVersion;if(!navReady()){busy=false;goalMessage.textContent='ピンを置きました。接続が戻ったら「経路を確認」を押してください。';updateButtons();draw();return}busy=true;goalMessage.textContent='経路を確認しています…';updateButtons();draw();try{const result=await api('preview',{x,y});if(version!==requestVersion)return;planned=result;planTime=Date.now();goalMessage.textContent=`目的地 X ${x.toFixed(2)} m ／ Y ${y.toFixed(2)} m。周囲と停止ボタンを確認して移動を開始してください。`}catch(error){if(version===requestVersion)goalMessage.textContent=error.message}finally{if(version===requestVersion){busy=false;updateButtons();draw()}}}
canvas.addEventListener('click',event=>{if(!pixelToWorld||!view||!state?.map||state?.navigation?.active||lease)return;const rect=canvas.getBoundingClientRect();const p=pixelToWorld(event.clientX-rect.left,event.clientY-rect.top);selectGoal(p.x,p.y)});
document.querySelector('#preview').onclick=()=>{const x=document.querySelector('#goal-x').value,y=document.querySelector('#goal-y').value;if(x===''||y===''||!Number.isFinite(Number(x))||!Number.isFinite(Number(y))){goalMessage.textContent='XとYを入力してください';return}selectGoal(Number(x),Number(y))};
for(const id of ['goal-x','goal-y'])document.querySelector('#'+id).addEventListener('input',()=>{planned=null;updateButtons()});
startButton.onclick=async()=>{if(!planned||startButton.disabled)return;busy=true;updateButtons();try{const result=await api('start',{plan_id:planned.plan_id});lease={run_id:result.run_id,lease:result.lease,seq:0,created_at:Date.now()/1000};planned=null;goalMessage.textContent='移動を開始しています…'}catch(error){goalMessage.textContent=error.message}finally{busy=false;updateButtons()}};
document.querySelector('#stop').onclick=async()=>{lease=null;planned=null;++requestVersion;busy=false;updateButtons();goalMessage.textContent='停止を要求しています…';try{await api('stop',{});goalMessage.textContent='停止を要求しました。機体が静止したことを確認してください。'}catch(error){goalMessage.textContent=error.message+'。停止ボタンで機体を止めてください'}};
setInterval(async()=>{if(!lease||heartbeatBusy)return;heartbeatBusy=true;const current=lease;try{await api('heartbeat',{...current,seq:++current.seq})}catch(error){if(lease===current){lease=null;planned=null;goalMessage.textContent='接続が途切れたため停止します。'+error.message}}finally{heartbeatBusy=false;updateButtons()}},400);
window.addEventListener('pagehide',()=>{lease=null});
pixelToWorld=(x,y)=>{const rect=canvas.getBoundingClientRect(),ppm=view.ppm*zoom;return{x:view.x+(x-rect.width/2)/ppm,y:view.y-(y-rect.height/2)/ppm}};
worldToPixel=(x,y)=>{const rect=canvas.getBoundingClientRect(),ppm=view.ppm*zoom;return[rect.width/2+(x-view.x)*ppm,rect.height/2-(y-view.y)*ppm]};
const baseDraw=draw;
draw=function(){
  baseDraw();updateButtons();const n=state?.navigation;
  if(n&&!busy){
    if(n.active){
      sawActive=true;
      goalMessage.textContent=n.message+(Number.isFinite(n.distance_m)?` ／ 残り ${n.distance_m.toFixed(2)} m`:'');
    }else if(!planned&&(sawActive||(lease&&n.bridge_received_at>=lease.created_at))&&['arrived','cancelled','error'].includes(n.state)){
      goalMessage.textContent=n.message;lease=null;sawActive=false;
    }else if(n.state==='offline'&&!planned&&!selected){goalMessage.textContent=n.message}
    else if(n.state==='idle'&&!selected){goalMessage.textContent=n.message}
  }
  if(!view||!state?.map)return;
  const path=n?.active?n.path:planned?.path;
  if(path?.length){
    ctx.save();ctx.lineWidth=3;ctx.strokeStyle='#15735c';ctx.setLineDash(n?.active?[]:[7,5]);ctx.beginPath();
    for(let i=0;i<path.length;i++){const p=worldToPixel(path[i][0],path[i][1]);i?ctx.lineTo(...p):ctx.moveTo(...p)}
    ctx.stroke();ctx.restore();
  }
  const goal=selected||(n?.goal?{x:n.goal[0],y:n.goal[1]}:null);
  if(goal){
    const[x,y]=worldToPixel(goal.x,goal.y);ctx.save();ctx.fillStyle=planned||n?.active?'#925100':'#626a73';ctx.strokeStyle='white';ctx.lineWidth=2;
    ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x-9,y-16);ctx.arc(x,y-18,10,Math.PI*.95,Math.PI*2.05);ctx.closePath();ctx.fill();ctx.stroke();
    ctx.fillStyle='white';ctx.beginPath();ctx.arc(x,y-18,3,0,Math.PI*2);ctx.fill();ctx.restore();
  }
};
function yaw(q){return Math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
function pose(frame){if(frame==='map')return {x:0,y:0,a:0};const t=state.transforms[frame];if(!t)return null;const p=pose(t.header.frame_id);if(!p)return null;const v=t.transform.translation,a=yaw(t.transform.rotation);return {x:p.x+Math.cos(p.a)*v.x-Math.sin(p.a)*v.y,y:p.y+Math.sin(p.a)*v.x+Math.cos(p.a)*v.y,a:p.a+a}}
function draw(){const box=canvas.getBoundingClientRect(),dpr=devicePixelRatio;canvas.width=box.width*dpr;canvas.height=box.height*dpr;ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,box.width,box.height);if(!state?.map)return;const m=state.map,w=m.info.width,h=m.info.height,r=m.info.resolution,o=m.info.origin.position; if(gridTime!==state.map_received_at){grid=document.createElement('canvas');grid.width=w;grid.height=h;const g=grid.getContext('2d'),im=g.createImageData(w,h);for(let y=0;y<h;y++)for(let x=0;x<w;x++){const v=m.data[y*w+x],i=((h-1-y)*w+x)*4,c=v<0?[197,206,216]:v>=50?[32,44,56]:[255,255,255];im.data.set([...c,255],i)}g.putImageData(im,0,0);gridTime=state.map_received_at}if(!view)view={x:o.x+w*r/2,y:o.y+h*r/2,ppm:Math.min((box.width-48)/(w*r),(box.height-48)/(h*r))};const ppm=view.ppm*zoom,s=ppm*r,l=box.width/2+(o.x-view.x)*ppm,top=box.height/2-(o.y+h*r-view.y)*ppm;ctx.imageSmoothingEnabled=false;ctx.drawImage(grid,l,top,w*s,h*s);const pixel=(x,y)=>[l+(x-o.x)/r*s,top+(h-(y-o.y)/r)*s];
const projected=state.scan_in_map,fresh=projected&&Date.now()/1000-state.scan_in_map_received_at<2;if(document.querySelector('#points').checked&&fresh){ctx.fillStyle='#c32931';for(const point of projected.points){const[x,y]=pixel(point[0],point[1]);ctx.fillRect(x-1.5,y-1.5,3,3)}}const robot=fresh?projected.robot_pose:pose('base_link');if(robot){const[x,y]=pixel(robot.x,robot.y);ctx.save();ctx.translate(x,y);ctx.rotate(-robot.a);ctx.fillStyle='#075bc5';ctx.strokeStyle='white';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(16,0);ctx.lineTo(-10,-9);ctx.lineTo(-6,0);ctx.lineTo(-10,9);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();document.querySelector('#pose').textContent=`位置 X ${robot.x.toFixed(2)} m ／ Y ${robot.y.toFixed(2)} m`}
ctx.fillStyle='#182b40';ctx.font='bold 14px system-ui';ctx.fillText('↑ ＋Y',18,24);ctx.fillText('＋X →',box.width-75,24);const bar=Math.min(1,w*r/3),length=bar/r*s;ctx.strokeStyle='#182b40';ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(20,box.height-25);ctx.lineTo(20+length,box.height-25);ctx.stroke();ctx.fillText(`${bar.toFixed(1)} m`,20,box.height-35)}
document.querySelector('#fit').onclick=()=>{zoom=1;view=null;draw()};document.querySelector('#plus').onclick=()=>{zoom=Math.min(zoom*1.5,8);draw()};document.querySelector('#minus').onclick=()=>{zoom=Math.max(zoom/1.5,.25);draw()};document.querySelector('#points').onchange=draw;window.addEventListener('resize',draw);
async function update(){try{const response=await fetch('/state',{cache:'no-store'});if(!response.ok)throw Error();state=await response.json();const age=Date.now()/1000-state.received_at;status.textContent=age>3?'接続が途切れています — 最後の地図を表示中':state.map?`受信中 · 地図更新 ${new Date(state.map_received_at*1000).toLocaleTimeString('ja-JP')} · ${state.scan_in_map&&Date.now()/1000-state.scan_in_map_received_at<2?'点群の時刻を同期済み':'姿勢に合う点群を待っています'}`:'地図データを待っています…';draw()}catch{status.textContent='接続できません — 中継の起動を確認してください'}finally{setTimeout(update,500)}}update();
