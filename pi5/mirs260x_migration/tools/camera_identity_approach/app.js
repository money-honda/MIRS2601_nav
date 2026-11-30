const ui=Object.fromEntries(['video','placeholder','message','help','status','statusText','count','fps','detectionFps','camera','pause','memory','directions','targetStatus','personChoices','releaseTarget','targetMessage'].map(id=>[id,document.getElementById(id)]));
let paused=false,previousUrl=null,validUntil=0,controller=null,displayTimes=[];
let latestData=null,selectedId=null;
const personButtons=new Map();
async function targetAction(action,person_id=null){
 try{
  const response=await fetch('/target',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action,person_id,frame_seq:latestData?.frame_seq}),signal:AbortSignal.timeout(2000)});
  const data=await response.json();if(!response.ok||!data.ok)throw Error(data.message||'選択できません');
  ui.targetMessage.textContent=action==='release'?'対象の選択を解除しました。':`${person_id}を対象に選びました。接近は別の開始操作が必要です。`;
 }catch(error){ui.targetMessage.textContent=error.message==='Failed to fetch'?'Piとの接続を確認してください。':error.message;}
}
ui.releaseTarget.addEventListener('click',()=>targetAction('release'));
function renderIdentity(data,detected){
 latestData=data;selectedId=data.identity?.selected_id??null;
 const present=new Set(detected?data.people.filter(p=>p.identity_state==='confirmed'&&p.person_id).map(p=>p.person_id):[]);
 const visible=selectedId&&present.has(selectedId);
 ui.targetStatus.textContent=selectedId?`${selectedId}：${visible?'本人を確認':'顔を確認できるまで待機'}`:'対象を選んでください';
 ui.releaseTarget.disabled=!selectedId;
 for(const pid of present){
  if(!personButtons.has(pid)){
   const button=document.createElement('button');button.type='button';button.addEventListener('click',()=>targetAction('select',pid));personButtons.set(pid,button);ui.personChoices.append(button);
  }
 }
 for(const [pid,button] of personButtons){
  button.hidden=!present.has(pid);button.disabled=!present.has(pid)||selectedId===pid;
  button.textContent=selectedId===pid?`${pid}を選択中`:`${pid}を対象にする`;
 }
}
function hide(message,help='USB接続とPiの電源を確認してください。'){
 validUntil=0;displayTimes=[];
 ui.video.hidden=true;ui.placeholder.hidden=false;ui.message.textContent=message;ui.help.textContent=help;ui.count.textContent='—';ui.fps.textContent='—';ui.detectionFps.textContent='—';ui.status.className='status';ui.statusText.textContent=message;
 if(previousUrl){URL.revokeObjectURL(previousUrl);previousUrl=null;}ui.video.removeAttribute('src');ui.directions.textContent='検知待ち';
 ui.targetStatus.textContent=selectedId?`${selectedId}：最新の顔識別結果を待機`:'顔を確認できるまで待機';
 for(const button of personButtons.values()){button.disabled=true;button.hidden=true;}
}
ui.pause.addEventListener('click',()=>{paused=!paused;ui.pause.setAttribute('aria-pressed',String(paused));ui.pause.textContent=paused?'映像表示を再開':'映像表示を一時停止';if(paused){controller?.abort();hide('映像の表示を一時停止しています','カメラでの検知はPiで続いています。');}});
document.addEventListener('visibilitychange',()=>{if(document.hidden){controller?.abort();hide('画面を非表示にしています','表示を戻すと最新の映像を取得します。');}});
setInterval(()=>{if(validUntil&&performance.now()>validUntil)hide('最新の映像を待っています');},100);

function show(data,jpeg,estimatedAge){
 ui.memory.textContent=data.memory_rss_mb!=null?`現在 ${data.memory_rss_mb.toFixed(0)} MB / 最大 ${data.memory_peak_mb.toFixed(0)} MB`:'計測中';
 ui.camera.textContent=data.camera?'Webカメラ接続済み':'USBカメラを待っています';
 if(!data.fresh||estimatedAge>1000){hide(data.fresh?'最新の映像を待っています':data.message);return;}
 if(!jpeg.length)return;
 const now=performance.now();
 validUntil=now+1000-Math.max(0,estimatedAge);
 const url=URL.createObjectURL(new Blob([jpeg],{type:'image/jpeg'}));
 if(previousUrl)URL.revokeObjectURL(previousUrl);previousUrl=url;
 ui.video.src=url;ui.video.hidden=false;ui.placeholder.hidden=true;
 const detectionAge=(data.detection_age_s??Infinity)*1000+Math.max(0,estimatedAge-data.frame_age_s*1000);
 const detected=data.detection_fresh&&detectionAge<=500;
 renderIdentity(data,detected);
 ui.count.textContent=detected?String(data.person_count):'—';
 const names={front:'正面',back:'背面',left:'画像の左向き',right:'画像の右向き'};
 ui.directions.style.whiteSpace='pre-line';
 const idStates={face_unavailable:'顔未確認',enrolling:'顔の特徴を確認中',confirming:'本人を再確認中',ambiguous:'判別が不確実'};
 ui.directions.textContent=detected?(data.people.map((p,i)=>`${p.person_id??(i+1)+'人目'}：${p.identity_state==='confirmed'?'顔を識別済み':idStates[p.identity_state]??'顔未確認'}\n体 ${names[p.body_direction]??'不明'}（${p.body_yaw_deg}°）\n顔 ${p.head_yaw_deg==null?'未検出':p.head_yaw_deg+'°'} / 方位 ${p.bearing_deg}°`).join('\n\n')||'人物未検出'):'検知結果を待っています';
 displayTimes.push(now);displayTimes=displayTimes.filter(t=>now-t<2000);
 ui.fps.textContent=displayTimes.length>1&&now-displayTimes[0]>=1000?((displayTimes.length-1)*1000/(now-displayTimes[0])).toFixed(1):'—';
 ui.detectionFps.textContent=detected&&data.detection_fps>0?data.detection_fps.toFixed(1):'—';
 ui.status.className='status live';ui.statusText.textContent=detected?'検知中・最新の映像':'映像配信中・検知結果を待っています';
}

async function stream(){
 if(paused||document.hidden){setTimeout(stream,200);return;}
 controller=new AbortController();
 let reader,watchdog;
 try{
  let lastReceived=performance.now();
  watchdog=setInterval(()=>{if(performance.now()-lastReceived>2000)controller.abort();},200);
  const response=await fetch('/stream',{cache:'no-store',signal:controller.signal});
  if(!response.ok)throw Error('stream');
  const serverTime=Number(response.headers.get('X-Server-Time'))*1000,started=performance.now();
  if(!Number.isFinite(serverTime))throw Error('clock');
  reader=response.body.getReader();
  let buffer=new Uint8Array(0);
  while(!paused&&!document.hidden){
   const chunk=await reader.read();if(chunk.done)throw Error('closed');
   lastReceived=performance.now();
   const next=new Uint8Array(buffer.length+chunk.value.length);next.set(buffer);next.set(chunk.value,buffer.length);buffer=next;
   let latest=null;
   while(buffer.length>=8){
    const view=new DataView(buffer.buffer,buffer.byteOffset,8),metaLength=view.getUint32(0),imageLength=view.getUint32(4);
    if(metaLength>65536||imageLength>1000000)throw Error('packet too large');
    const length=8+metaLength+imageLength;if(buffer.length<length)break;
    const data=JSON.parse(new TextDecoder().decode(buffer.subarray(8,8+metaLength)));
    latest={data,jpeg:buffer.slice(8+metaLength,length)};buffer=buffer.slice(length);
   }
   if(latest){
    const age=serverTime+(performance.now()-started)-latest.data.captured_at*1000;
    show(latest.data,latest.jpeg,Math.max(latest.data.frame_age_s*1000||0,age));
   }
  }
 }catch(error){if(!paused&&!document.hidden){console.warn('Camera stream:',error.name,error.message);hide('Piに接続できません','Piの電源とSSH中継を確認してください。');ui.status.className='status error';}}
 finally{clearInterval(watchdog);controller.abort();if(reader)await reader.cancel().catch(()=>{});setTimeout(stream,500);}
}
stream();

