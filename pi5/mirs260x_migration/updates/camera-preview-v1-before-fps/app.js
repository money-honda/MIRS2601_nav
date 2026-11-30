const ui=Object.fromEntries(['video','placeholder','message','help','status','statusText','count','fps','camera','pause'].map(id=>[id,document.getElementById(id)]));
let paused=false,previousUrl=null,validUntil=0;
function hide(message,help='USB接続とPiの電源を確認してください。'){
 validUntil=0;
 ui.video.hidden=true;ui.placeholder.hidden=false;ui.message.textContent=message;ui.help.textContent=help;ui.count.textContent='—';ui.fps.textContent='—';ui.status.className='status';ui.statusText.textContent=message;
 if(previousUrl){URL.revokeObjectURL(previousUrl);previousUrl=null;}ui.video.removeAttribute('src');
}
ui.pause.addEventListener('click',()=>{paused=!paused;ui.pause.setAttribute('aria-pressed',String(paused));ui.pause.textContent=paused?'映像表示を再開':'映像表示を一時停止';if(paused)hide('映像の表示を一時停止しています','カメラでの検知はPiで続いています。');});
document.addEventListener('visibilitychange',()=>{if(document.hidden)hide('画面を非表示にしています','表示を戻すと最新の映像を取得します。');});
setInterval(()=>{if(validUntil&&performance.now()>validUntil)hide('最新の映像を待っています');},100);
async function poll(){
 try{
  if(paused||document.hidden)return;
  const received=performance.now();
  const response=await fetch('/status',{cache:'no-store',signal:AbortSignal.timeout(2000)});if(!response.ok)throw Error('status');
  const data=await response.json();
  if(paused||document.hidden)return;
  ui.camera.textContent=data.camera?'Webカメラ接続済み':'USBカメラを待っています';
  if(!data.fresh){hide(data.message,data.state==='no_camera'?'PiのUSBポートにWebカメラを接続してください。':'最新の映像が届くまでお待ちください。');return;}
  const frame=await fetch('/frame.jpg',{cache:'no-store',signal:AbortSignal.timeout(1500)});if(!frame.ok)throw Error('frame');
  const url=URL.createObjectURL(await frame.blob());
  if(paused||document.hidden||performance.now()-received+data.frame_age_s*1000>1000){URL.revokeObjectURL(url);hide('最新の映像を待っています');return;}
  validUntil=received+1000-data.frame_age_s*1000;
  if(previousUrl)URL.revokeObjectURL(previousUrl);previousUrl=url;ui.video.src=url;ui.video.hidden=false;ui.placeholder.hidden=true;ui.count.textContent=String(data.person_count);ui.fps.textContent=data.fps>0?data.fps.toFixed(1):'—';ui.status.className='status live';ui.statusText.textContent='検知中・最新の映像';
 }catch(error){hide('Piに接続できません','Piの電源とSSH中継を確認してください。');ui.status.className='status error';}
 finally{setTimeout(poll,250);}
}
poll();
