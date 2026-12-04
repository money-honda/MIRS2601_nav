'use strict';
const $ = id => document.getElementById(id);
let token = '', state = null, previousOffer = '', busy = false;
const terminal = new Set(['idle','finished','cancelled','error']);
async function api(op, body) {
  if (!token) token = (await (await fetch('/api/token', {cache:'no-store'})).json()).token;
  const response = await fetch('/api/' + op, {method:'POST', headers:{'Content-Type':'application/json','X-MIRS-Token':token}, body:JSON.stringify(body)});
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || '操作を受け付けられません');
  return result.state;
}
function render(next) {
  state = next;
  const done = terminal.has(state.state);
  const mode = state.mode === 'demo' ? '模擬モード：機体・カメラは動作しません。測定値もサンプルです。' : '実機モード：開始すると目的地への走行とカメラ測定を行います。';
  if ($('mode').textContent !== mode) $('mode').textContent = mode;
  if ($('status').textContent !== state.message) $('status').textContent = state.message;
  $('start-form').hidden = !done;
  $('start').disabled = busy;
  $('cancel').hidden = done;
  $('offer').hidden = state.state !== 'offering';
  const phases = {moving:0,analyzing:1,survey:2,offering:3,game:3};
  document.querySelectorAll('.steps li').forEach((el,i) => {el.classList.toggle('current',i === phases[state.state]); if(i === phases[state.state]) el.setAttribute('aria-current','step'); else el.removeAttribute('aria-current');});
  if (!state.session_id && !$('goal-x').value && state.mode === 'demo') { $('goal-x').value = '0.5'; $('goal-y').value = '0'; }
  if (state.state === 'offering' && previousOffer !== state.stage_token) {
    previousOffer = state.stage_token;
    $('game-select').replaceChildren(...state.games.map(game => {const option = document.createElement('option'); option.value = game.id; option.textContent = game.title; return option;}));
    $('game-select').value = state.recommended_game_id;
    describe();
  }
  const frame = $('content');
  if (state.content_url) {
    if (frame.getAttribute('src') !== state.content_url) frame.src = state.content_url;
    frame.hidden = false;
  } else {frame.hidden = true; frame.removeAttribute('src');}
}
function describe() { $('game-description').textContent = state.games.find(g => g.id === $('game-select').value)?.description || ''; }
async function action(task) {
  if (busy) return;
  busy = true; $('error').textContent = '';
  document.querySelectorAll('button').forEach(b => b.disabled = true);
  try {const next = await task(); if(next) render(next);} catch(error) {$('error').textContent = error.message;}
  finally {busy = false; document.querySelectorAll('button').forEach(b => b.disabled = false);}
}
$('start-form').onsubmit = event => {event.preventDefault(); action(() => api('start',{goal:{x:Number($('goal-x').value),y:Number($('goal-y').value)}}));};
$('game-select').onchange = describe;
$('play').onclick = () => action(() => api('decision',{session_id:state.session_id,stage_token:state.stage_token,play:true,game_id:$('game-select').value}));
$('decline').onclick = () => action(() => api('decision',{session_id:state.session_id,stage_token:state.stage_token,play:false}));
$('cancel').onclick = () => action(() => api('cancel',{session_id:state.session_id}));
async function poll() {
  try {
    const response = await fetch('/api/status',{cache:'no-store'});
    if (!response.ok) throw new Error('接続を確認してください');
    const next = await response.json(); render(next);
    if (next.session_id && !terminal.has(next.state)) await api('heartbeat',{session_id:next.session_id});
  } catch(error) {$('error').textContent = '接続を確認してください。' + error.message;}
  setTimeout(poll,350);
}
poll();
