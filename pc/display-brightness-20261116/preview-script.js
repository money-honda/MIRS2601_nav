
const full=document.querySelector('#full'),head=document.querySelector('#head'),size=document.querySelector('#size');let selected=null;
const brightness=document.querySelector('#brightness');
function setBrightness(value){const level=Math.max(20,Math.min(100,Number(value)));brightness.value=level;document.querySelector('#brightnessvalue').textContent=level+'%';for(const image of [full,head])image.style.filter='brightness('+level+'%)';for(const button of document.querySelectorAll('[data-brightness]'))button.setAttribute('aria-pressed',String(Number(button.dataset.brightness)===level));}
brightness.addEventListener('input',()=>setBrightness(brightness.value));
for(const button of document.querySelectorAll('[data-brightness]'))button.addEventListener('click',()=>setBrightness(button.dataset.brightness));
setBrightness(brightness.value);
for(const [image,path] of [[full,'/stream/full'],[head,'/stream/head']]){
image.src=path;
image.onerror=()=>setTimeout(()=>{image.src=path+'?reconnect='+Date.now();},1000);
}
async function select(value){await fetch('/select',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(value)});}
full.onclick=e=>{const r=full.getBoundingClientRect();selected={u:(e.clientX-r.left)/r.width,v:(e.clientY-r.top)/r.height};select({...selected,fraction:+size.value/100});};
size.oninput=()=>{document.querySelector('#sizevalue').textContent=size.value;if(selected)select({...selected,fraction:+size.value/100});};
document.querySelector('#auto').onclick=()=>{selected=null;select({mode:'auto'});};
async function update(){try{const s=await(await fetch('/status')).json();
document.querySelector('#status').textContent=s.fresh?`撮影：${s.native_width} × ${s.native_height} ／ ${s.selection_mode==='auto'?'自動検出':'手動指定'}\n${s.face_detected?(s.facing_robot?'機体の方を向いています':'顔の向きを検出しています'):'顔の向きは未確認'}${s.face_detected?'（左右 '+s.yaw_deg+'°、上下 '+s.pitch_deg+'°）':''}\n解析：${s.processing_fps??'—'} fps ／ 処理時間：${s.processing_ms} ms\n映像は連続配信中（解析fpsとPCの表示速度は異なります）`:(s.message||'映像の更新を待っています');
full.style.visibility=s.fresh?'visible':'hidden';head.style.visibility=s.fresh&&s.head_box?'visible':'hidden';
document.querySelector('#detail').textContent=s.fresh&&s.head_box?`元画像の切り出し：${s.crop_width} × ${s.crop_height}画素 → 幅640で表示`:'頭部未検出。全体映像の頭部をクリックできます。';
}catch(e){document.querySelector('#status').textContent='接続を確認しています';full.style.visibility='hidden';head.style.visibility='hidden';}finally{setTimeout(update,250);}}update();
