/* Endpoints are stored in the ROS map frame, independently of display rotation. */
(()=>{
  const panel=document.createElement('section');
  panel.id='wall-panel';panel.setAttribute('aria-label','仮想壁');
  panel.style.cssText='background:white;border:1px solid var(--line);border-radius:12px;padding:12px 16px;margin-bottom:12px';
  panel.innerHTML=`<label><input id="wall-mode" type="checkbox">仮想壁を描く</label>
    <p>ONにして始点・終点をクリックすると保存します。紫の線は経路を通せない壁です。Escで描画を取り消します。</p>
    <p id="wall-message" role="status" aria-live="polite">仮想壁を読み込み中…</p>
    <details><summary>座標で壁を追加・保存済みの壁を削除</summary>
    <form id="wall-coordinates"><label>始点X <input name="ax" type="number" step="any" required></label><label>始点Y <input name="ay" type="number" step="any" required></label><label>終点X <input name="bx" type="number" step="any" required></label><label>終点Y <input name="by" type="number" step="any" required></label><button type="submit">壁を追加</button><small>表示中の地図座標（m）</small></form>
    <ol id="wall-list"></ol></details>`;
  document.querySelector('#area').before(panel);
  const style=document.createElement('style');style.textContent='#wall-coordinates{display:flex;gap:8px;flex-wrap:wrap}#wall-coordinates input{width:90px;height:40px}#wall-list li{margin:8px 0}#wall-panel p{font-size:14px}';document.head.append(style);
  const mode=panel.querySelector('#wall-mode'),message=panel.querySelector('#wall-message'),list=panel.querySelector('#wall-list');
  let saved=null,first=null,hover=null,saving=false,loading=false,lastError='',generation=0;
  function session(){const t=state?.map?.info?.map_load_time;return t?`${t.sec}:${t.nanosec}`:null}
  function ready(){return saved&&saved.map_session===session()&&!saving&&!state?.navigation?.active&&state?.navigation?.state!=='offline'&&!lease&&serverNow()-state.received_at<5}
  function cancel(){first=null;hover=null}
  function show(){
    const ok=ready();mode.disabled=!ok;
    if(saved?.map_session!==session()||state?.navigation?.active||lease){mode.checked=false;cancel()}
    panel.querySelectorAll('form input,form button,#wall-list button').forEach(e=>e.disabled=!ok);
    message.textContent=saving?'仮想壁を保存しています…':lastError||(!saved?'仮想壁を読み込み中…':saved.map_session!==session()?'新しい地図の仮想壁を読み込み中…':!ok?'停止・接続復帰後に仮想壁を編集できます。':first?'終点をクリックしてください。Escで取り消し。':`保存済み ${saved.walls.length} 本。${mode.checked?'始点をクリックしてください。':'「仮想壁を描く」をONにして追加できます。'}`);
  }
  function renderList(){
    list.replaceChildren();
    saved?.walls.forEach((w,i)=>{const li=document.createElement('li'),button=document.createElement('button');li.append(w.map(p=>{const q=rotatePoint(p[0],p[1],displayAngle);return `(${q.x.toFixed(2)}, ${q.y.toFixed(2)})`}).join(' → ')+' m ');button.textContent='削除';button.setAttribute('aria-label',`仮想壁 ${i+1} を削除`);button.onclick=()=>save(saved.walls.filter((_,j)=>j!==i));li.append(button);list.append(li)});
  }
  async function refresh(){
    if(loading||saving)return;loading=true;const version=generation;
    try{const r=await fetch('/api/walls',{cache:'no-store'});if(!r.ok)throw Error('仮想壁を取得できません。制御側との接続を確認してください');const next=await r.json();
      if(version!==generation)return;
      if(!saved||next.revision!==saved.revision){cancel();saved=next;planned=null;renderList();draw()}
      if(lastError.startsWith('仮想壁を取得'))lastError='';
    }catch(e){lastError=e.message}finally{loading=false;show()}
  }
  async function save(walls){
    if(!ready())return;
    if(walls.length>200){lastError='仮想壁は200本までです';show();return}
    saving=true;++generation;planned=null;busy=false;++requestVersion;cancel();show();draw();
    try{const result=await api('walls',{walls,map_session:saved.map_session,revision:saved.revision});saved=result;lastError='';renderList();goalMessage.textContent='仮想壁を更新しました。経路を確認し直してください。'}
    catch(e){lastError=e.message}
    finally{saving=false;show();draw();refresh()}
  }
  function add(a,b){if(Math.hypot(a.x-b.x,a.y-b.y)<.05){lastError='壁の長さは5cm以上にしてください';cancel();show();draw();return}save([...saved.walls,[[a.x,a.y],[b.x,b.y]]])}
  mode.onchange=()=>{cancel();lastError='';show();draw()};
  canvas.addEventListener('pointerdown',e=>{if(mode.checked){e.stopImmediatePropagation();canvas.focus()}},true);
  canvas.addEventListener('click',e=>{
    if(!mode.checked)return;e.stopImmediatePropagation();if(!ready()||!pixelToWorld||!view)return;
    const r=canvas.getBoundingClientRect(),point=pixelToWorld(e.clientX-r.left,e.clientY-r.top);lastError='';
    if(!first){first=point;hover=point;show();draw()}else add(first,point);
  },true);
  canvas.addEventListener('pointermove',e=>{if(!first)return;const r=canvas.getBoundingClientRect();hover=pixelToWorld(e.clientX-r.left,e.clientY-r.top);draw()});
  window.addEventListener('keydown',e=>{if(e.key==='Escape'){cancel();show();draw()}});
  panel.querySelector('form').onsubmit=e=>{e.preventDefault();if(!ready())return;const f=new FormData(e.target),v=['ax','ay','bx','by'].map(k=>Number(f.get(k)));if(!v.every(Number.isFinite))return;add(rotatePoint(v[0],v[1],-displayAngle),rotatePoint(v[2],v[3],-displayAngle))};
  const previousDraw=draw;
  draw=function(){previousDraw();show();if(!view||!saved||saved.map_session!==session())return;
    ctx.save();ctx.strokeStyle='#8b32ad';ctx.fillStyle='#8b32ad';ctx.lineWidth=4;
    const line=(a,b)=>{ctx.beginPath();ctx.moveTo(...worldToPixel(...a));ctx.lineTo(...worldToPixel(...b));ctx.stroke()};
    saved.walls.forEach(w=>line(...w));
    if(first&&hover){ctx.setLineDash([6,5]);line([first.x,first.y],[hover.x,hover.y]);const [x,y]=worldToPixel(first.x,first.y);ctx.beginPath();ctx.arc(x,y,5,0,2*Math.PI);ctx.fill()}
    ctx.restore();
  };
  refresh();setInterval(refresh,1500);
})();
