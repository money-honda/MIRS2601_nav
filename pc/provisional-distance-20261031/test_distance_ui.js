const fs=require('fs'),vm=require('vm'),assert=require('assert');
const source=fs.readFileSync(__dirname+'/candidate/live-map.html','utf8');
const elements=new Map(),calls=[];
function element(id){if(!elements.has(id))elements.set(id,{value:id==='#forward-distance'?'1':'',textContent:'',style:{},listeners:{},
  addEventListener(name,fn){this.listeners[name]=fn},insertAdjacentHTML(){},setAttribute(){},
  getBoundingClientRect(){return{width:900,height:600,left:0,top:0}},
  getContext(){return{setTransform(){},clearRect(){}}},focus(){this.focused=true}});return elements.get(id)}
const context=vm.createContext({Math,Date,Number,Array,JSON,Error,Promise,AbortSignal,console,devicePixelRatio:1,
  document:{querySelector:element},window:{addEventListener(){}},setInterval(){},setTimeout(){},
  fetch:async(url,options)=>{
    if(url==='/api/session')return{ok:true,json:async()=>({token:'test'})};
    const body=JSON.parse(options.body);calls.push({url,body});
    const goal=body.distance_m?[5,-2+body.distance_m*.30407953723132325]:[body.x,body.y];
    return{ok:true,json:async()=>({ok:true,plan_id:'test',goal,path:[[5,-2],goal],distance_scale:body.distance_m?.30407953723132325:1})};
  }});
vm.runInContext(fs.readFileSync(__dirname+'/candidate/map_view.js','utf8'),context);
for(const match of source.matchAll(/<script>([\s\S]*?)<\/script>/g))vm.runInContext(match[1].replace(/update\(\);\s*$/,''),context);
vm.runInContext(`state={received_at:Date.now()/1000,map:null,navigation:{active:false,state:'idle',map_fresh:true,guard_fresh:true,max_goal_distance_m:20,pose:{x:5,y:-2,a:Math.PI/2},provisional_distance_correction:{active:true,map_metres_per_real_metre:.30407953723132325}}};updateButtons()`,context);
const settle=async()=>{for(let i=0;i<12;i++)await Promise.resolve()};
(async()=>{
  assert(element('#distance-help').textContent.includes('仮補正'));
  element('#distance-preview').onclick();await settle();
  assert.deepStrictEqual(calls[0].body,{distance_m:1});
  assert.equal(element('#start').disabled,false);
  assert(element('#goal-message').textContent.includes('前へ 1.00 m（仮補正あり）'));
  assert.equal(Number(element('#goal-x').value),5);assert.equal(Number(element('#goal-y').value),-1.70);
  element('#forward-distance').value='20.01';element('#forward-distance').listeners.input();
  assert.equal(element('#start').disabled,true);
  element('#distance-preview').onclick();await settle();assert.equal(calls.length,1);
  assert(element('#goal-message').textContent.includes('20m以内'));
  element('#goal-x').value='7';element('#goal-y').value='8';element('#preview').onclick();await settle();
  assert.deepStrictEqual(calls[1].body,{x:7,y:8});
  vm.runInContext('state.navigation.active=true;updateButtons()',context);
  assert.equal(element('#distance-preview').disabled,true);assert.equal(element('#forward-distance').disabled,true);
  vm.runInContext('state.navigation.active=false;state.navigation.provisional_distance_correction.active=false;updateButtons()',context);
  assert(element('#distance-help').textContent.includes('OFF'));
  console.log('PASS: corrected forward preview, units/help, mapped marker, stale-plan invalidation, range validation, unchanged map coordinates, active lock and correction OFF');
})().catch(e=>{console.error(e);process.exitCode=1});
