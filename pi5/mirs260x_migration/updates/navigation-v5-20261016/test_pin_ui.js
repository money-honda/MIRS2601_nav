const fs=require('fs'),vm=require('vm'),assert=require('assert');
const scripts=fs.readFileSync(__dirname+'/map_view.js','utf8')+'\n'+[...fs.readFileSync(__dirname+'/live-map.html','utf8').matchAll(/<script>([\s\S]*?)<\/script>/g)].map(x=>x[1]).join('\n');
const calls=[],elements={},windowEvents={},paint=[];
const drawing=new Proxy({createImageData:(w,h)=>({data:new Uint8ClampedArray(w*h*4)}),
  fillRect(...args){paint.push({op:'fillRect',args,color:this.fillStyle})},
  drawImage(...args){paint.push({op:'drawImage',args})},
  strokeRect(...args){paint.push({op:'strokeRect',args})}},
  {get:(o,k)=>k in o?o[k]:()=>{}});
function element(){return {value:'',disabled:false,checked:true,textContent:'',style:{},events:{},addEventListener(name,fn){this.events[name]=fn},setPointerCapture(){},setAttribute(){},insertAdjacentHTML(){},getBoundingClientRect(){return {width:800,height:500,left:0,top:0}},getContext(){return drawing}}}
const now=Date.now()/1000;
const fixture={received_at:now,map_received_at:now,map:{info:{width:100,height:100,resolution:.1,origin:{position:{x:-5,y:-5}}},data:new Array(10000).fill(0)},transforms:{},navigation:{state:'offline',active:false,message:'未接続'}};
const context=vm.createContext({document:{querySelector:s=>elements[s==='canvas'?'#map':s]??=(element()),createElement:()=>element()},window:{addEventListener(name,fn){windowEvents[name]=fn}},devicePixelRatio:1,Date,Math,Number,Uint8ClampedArray,AbortSignal,setInterval(){},setTimeout(){},fetch:async(url,options)=>{
  calls.push({url,options});return {ok:true,json:async()=>url==='/state'?fixture:url==='/api/session'?{token:'unit-test'}:{ok:true,plan_id:'unit-plan',path:[[0,0],[1,2]]}};
}});
(async()=>{
  vm.runInContext(scripts,context);await vm.runInContext('update()',context);
  await vm.runInContext('selectGoal(1,2)',context);
  assert.equal(vm.runInContext('selected.x',context),1);
  assert.equal(elements['#start'].disabled,true);
  assert(elements['#goal-message'].textContent.includes('ピンを置きました'));
  assert(!calls.some(c=>c.url==='/api/nav/preview'));
  vm.runInContext("state.navigation={state:'idle',active:false,map_fresh:true,guard_fresh:true};updateButtons()",context);
  await vm.runInContext('selectGoal(1,2)',context);
  assert.equal(elements['#start'].disabled,false);
  assert.equal(calls.filter(c=>c.url==='/api/nav/preview').length,1);
  assert(!calls.some(c=>c.url==='/api/nav/start'));
  assert(vm.runInContext('(()=>{const p=worldToPixel(1,2),q=pixelToWorld(...p);return Math.abs(q.x-1)<1e-9&&Math.abs(q.y-2)<1e-9})()',context));
  vm.runInContext("planned=null;state.navigation={state:'cancelled',active:false,message:'old message'};goalMessage.textContent='new preview error';draw()",context);
  assert.equal(elements['#goal-message'].textContent,'new preview error');
  vm.runInContext('displayAngle=.37;zoom=3;draw()',context);
  const image=paint.findLastIndex(p=>p.op==='drawImage'),border=paint[image+1],padding=paint[image-1];
  assert.equal(border.op,'strokeRect','Whole-map border was not axis-aligned');
  assert.equal(padding.op,'fillRect');assert.equal(padding.color,'#c5ced8','Unknown padding was not marked unknown');
  assert.deepEqual(border.args,padding.args,'Unknown padding and whole-map border differ');
  assert(border.args.every(Number.isFinite)&&border.args[2]>0&&border.args[3]>0);
  assert.equal(paint[image].args[0].width,100,'Original occupancy cells were resampled');
  assert(vm.runInContext('(()=>{const p=worldToPixel(1,2),q=pixelToWorld(...p);return Math.abs(q.x-1)<1e-9&&Math.abs(q.y-2)<1e-9})()',context));
  const before=vm.runInContext('JSON.stringify(selected)',context),previews=calls.filter(c=>c.url==='/api/nav/preview').length;
  const e=elements['#map'].events;
  e.pointerdown({button:0,pointerId:1,clientX:200,clientY:200});
  e.pointermove({pointerId:1,clientX:300,clientY:250});e.pointerup({pointerId:1,type:'pointerup'});
  e.click({clientX:300,clientY:250});
  assert.equal(vm.runInContext('JSON.stringify(selected)',context),before,'Drag placed a goal');
  assert.equal(calls.filter(c=>c.url==='/api/nav/preview').length,previews,'Drag requested a route');
  const centre=vm.runInContext('view.x',context);elements['#pan-right'].onclick();assert.notEqual(vm.runInContext('view.x',context),centre);
  const pinBeforeKeys=vm.runInContext('JSON.stringify(selected)',context),requestsBeforeKeys=calls.length;
  for(const key of ['ArrowLeft','ArrowRight','ArrowUp','ArrowDown']){
    const old=vm.runInContext('JSON.stringify(view)',context);let prevented=false;
    windowEvents.keydown({key,target:{closest:()=>null},preventDefault(){prevented=true}});
    assert(prevented);assert.notEqual(vm.runInContext('JSON.stringify(view)',context),old);
  }
  for(const extra of [{target:{closest:()=>({})}},{target:{isContentEditable:true}},{ctrlKey:true},{altKey:true},{metaKey:true},{isComposing:true}]){
    const old=vm.runInContext('JSON.stringify(view)',context);
    windowEvents.keydown({key:'ArrowUp',...extra,preventDefault(){throw Error('Editing key was intercepted')}});
    assert.equal(vm.runInContext('JSON.stringify(view)',context),old);
  }
  assert.equal(vm.runInContext('JSON.stringify(selected)',context),pinBeforeKeys);
  assert.equal(calls.length,requestsBeforeKeys,'Arrow keys sent a robot request');
  vm.runInContext("state.navigation={state:'idle',active:false,map_fresh:true,guard_fresh:true};displayAngle=.37",context);
  elements['#goal-x'].value='1';elements['#goal-y'].value='2';await elements['#preview'].onclick();
  const body=JSON.parse(calls.filter(c=>c.url==='/api/nav/preview').at(-1).options.body);
  assert(Math.abs(body.x-(Math.cos(.37)+2*Math.sin(.37)))<1e-9,'Display goal was not converted to ROS coordinates');
  assert(!calls.some(c=>c.url==='/api/nav/start'));
  console.log('PASS: offline pin placement, connected preview, explicit start required, coordinate round-trip, preview feedback preserved');
  console.log('PASS: rotated/zoomed coordinates, dragging cannot place or start goal, arrow buttons, displayed coordinate input conversion');
})().catch(error=>{console.error(error);process.exitCode=1});
