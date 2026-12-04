// Check the actual map scripts with another PC's clock and expired LAN login.
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const scripts=fs.readFileSync(__dirname+'/map_view.js','utf8')+'\n'+[...fs.readFileSync(__dirname+'/live-map.html','utf8').matchAll(/<script>([\s\S]*?)<\/script>/g)].map(x=>x[1]).join('\n');
const now=Date.now()/1000,elements={},calls=[];
let unauthorized=false,reloads=0;
const ctx=new Proxy({createImageData:(w,h)=>({data:new Uint8ClampedArray(w*h*4)})},{get:(o,k)=>k in o?o[k]:()=>{}});
function element(){return{value:'',checked:true,style:{},addEventListener(){},setAttribute(){},insertAdjacentHTML(){},getBoundingClientRect(){return{width:800,height:500,left:0,top:0}},getContext(){return ctx}}}
class ClientDate extends Date {static now(){return (now+600)*1000}}
const fixture={bridge_server_time:now,received_at:now,map_received_at:now,scan_in_map_received_at:now,transforms:{},
 map:{info:{width:10,height:10,resolution:.1,origin:{position:{x:0,y:0}}},data:new Array(100).fill(0)},
 navigation:{state:'idle',message:'停止中',active:false,map_fresh:true,guard_fresh:true}};
const context=vm.createContext({document:{querySelector:s=>elements[s==='canvas'?'#map':s]??=element(),createElement:element},window:{addEventListener(){},location:{reload(){reloads++}}},
 Date:ClientDate,Math,Number,devicePixelRatio:1,AbortSignal,setTimeout(){},setInterval(){},
 fetch:async(url,options)=>{calls.push({url,options});return{ok:!unauthorized,status:unauthorized?401:200,json:async()=>url==='/state'?fixture:url==='/api/session'?{token:'test'}:{ok:true,plan_id:'test',path:[[0,0],[1,0]]}}}});
(async()=>{
 vm.runInContext(scripts,context);await vm.runInContext('update()',context);
 assert.equal(vm.runInContext('navReady()',context),true,'A viewer clock ten minutes ahead blocked valid data');
 assert(elements['#status'].textContent.includes('受信中'));
 fixture.received_at=now-10;fixture.scan_in_map_received_at=now-10;
 await vm.runInContext('update()',context);
 assert.equal(vm.runInContext('navReady()',context),false,'Stale data appeared fresh after clock correction');
 assert(elements['#status'].textContent.includes('接続が途切れています'));
 fixture.received_at=now;fixture.scan_in_map_received_at=now;
 await vm.runInContext('update()',context);await vm.runInContext('selectGoal(1,0)',context);
 assert(calls.some(c=>c.url==='/api/nav/preview'));
 assert(!calls.some(c=>c.url==='/api/nav/start'),'Loading a shared map started motion');
 unauthorized=true;await vm.runInContext('update()',context);
 assert(reloads>0,'Expired LAN login did not return to the connection page');
 console.log('PASS: viewer clock offset, stale data rejected, preview without automatic start, expired login returns to connection page');
})().catch(error=>{console.error(error);process.exitCode=1});
