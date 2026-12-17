'use strict';
const title = document.getElementById('title');
const message = document.getElementById('message');
const error = document.getElementById('error');
const actions = document.getElementById('actions');
const content = document.getElementById('content');
const standalone = new URLSearchParams(location.search).get('standalone') === '1';
if (standalone) document.body.classList.add('standalone');
// Robot screen (?kiosk=1): the standby face is created once and stays; pages are layered on top of it.
const kiosk = new URLSearchParams(location.search).get('kiosk') === '1';
if (kiosk) {
  document.body.classList.add('kiosk');
  const face = document.createElement('iframe');
  face.id = 'standby';
  face.src = '/standby';
  face.title = '待機画面';
  face.tabIndex = -1;
  document.body.prepend(face);
  // Keep the monitor on (Screen Wake Lock); it is released whenever the page is hidden, so ask again.
  const awake = () => navigator.wakeLock?.request('screen').catch(() => {});
  awake();
  document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') awake(); });
}
let state = {};
let activeKey = '';
let busy = false;
let surveyTransitionTimer;
const connectionError = 'セルフチェックのサーバーに再接続しています。';

async function post(action, args) {
  const response = await fetch('/api/' + action, {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({id: state.id, ...args}),
    signal: AbortSignal.timeout(8000)
  });
  const result = await response.json();
  if (!response.ok) throw Error(result.error || '操作に失敗しました');
  render(result);
}

async function run(task) {
  if (busy) return;
  busy = true;
  error.textContent = '';
  for (const button of actions.querySelectorAll('button')) button.disabled = true;
  try { await task(); }
  catch (err) { error.textContent = err.message || '通信に失敗しました'; }
  finally {
    busy = false;
    for (const button of actions.querySelectorAll('button')) button.disabled = false;
  }
}

function button(label, task) {
  const el = document.createElement('button');
  el.type = 'button';
  el.textContent = label;
  el.addEventListener('click', () => run(task));
  actions.append(el);
}

function frame(url, label, game = false) {
  const el = document.createElement('iframe');
  el.src = url === '/game' && state.game ? '/game#list' : url;
  el.title = label;
  el.allow = game ? 'gamepad *' : 'gamepad';
  if (game) el.setAttribute('sandbox', 'allow-scripts');
  el.addEventListener('load', () => el.focus());
  content.append(el);
}


let penguinReadyAt = Infinity;
if (standalone) {
  const penguin = document.createElement('iframe');
  penguin.title = '測定中';
  penguin.addEventListener('load', () => {
    requestAnimationFrame(() => {
      penguinReadyAt = performance.now() + 3000;
    });
  }, {once: true});
  penguin.src = '/standby';
  content.replaceChildren(penguin);
}

function waitingForMeasurement(next) {
  if (!standalone || !next.stress_enabled) return false;
  if (next.phase === 'stress') return true;
  return next.phase === 'survey' && (next.stress !== 'completed' ||
    !Number.isFinite(next.stress_index) || performance.now() < penguinReadyAt);
}

function render(next) {
  if (waitingForMeasurement(next)) return;
  if (state.phase === 'survey' && next.id === state.id && next.survey_completed && next.phase !== 'survey') {
    if (surveyTransitionTimer === undefined) {
      const result = document.createElement('div');
      result.id = 'result';
      result.textContent = 'ご協力ありがとうございました。';
      document.body.append(result);
      surveyTransitionTimer = setTimeout(() => {
        result.replaceChildren();
        const line = (label, value) => {
          const row = document.createElement('p');
          row.textContent = label + '：' + (value ?? '測定なし');
          result.append(row);
        };
        line('アンケートのストレス値(STAI-6, 20〜80)', next.survey_score ?? state.survey_score);
        line('カメラのストレス値(0〜100)', next.stress_index ?? state.stress_index);
        surveyTransitionTimer = setTimeout(() => {
          result.remove();
          state = next;
          surveyTransitionTimer = undefined;
          render(next);
        }, 5000);
      }, 2000);
    }
    return;
  }
  state = next;
  const key = String(state.id) + ':' + state.phase;
  if (activeKey === key) return;
  activeKey = key;
  if (state.phase === 'game') {  // the game is the whole page; its exit button ends the session
    location.replace('/games/' + encodeURIComponent(state.game) + '?id=' + encodeURIComponent(state.id) +
                     (kiosk ? '&kiosk=1' : standalone ? '&standalone=1' : ''));
    return;
  }
  document.getElementById('mode').textContent = state.mode === 'demo' ? 'PCデモ・走行模擬' : '停止状態での統合試験';
  actions.replaceChildren();
  content.replaceChildren();
  message.textContent = '';
  error.textContent = '';
  if (kiosk) {  // everything else (waiting, measuring, approaching, finished) shows only the standby face
    if (state.phase === 'survey') frame('/ui3?id=' + encodeURIComponent(state.id), 'セルフチェック');
    if (state.phase === 'offer') frame('/game', 'ゲームを選択', true);
    return;
  }
  if (standalone) {
    if (state.phase === 'survey') frame('/ui3?id=' + encodeURIComponent(state.id), 'セルフチェック');
    if (state.phase === 'offer') frame('/game', 'ゲームを選択', true);
    if (state.phase === 'game') frame('/games/' + encodeURIComponent(state.game), state.game, true);
    return;
  }
  switch (state.phase) {
    case 'idle':
      title.textContent = 'セルフチェック';
      message.textContent = state.mode === 'demo' ? '接近・停止を模擬し、コントローラー版の6問を試せます。' :
        '設置試験用です。機体を停止させてから開始してください。';
      button('チェックを開始', () => post('start', {}));
      break;
    case 'consent':
      title.textContent = 'カメラによる状態推定';
      message.textContent = '測定する場合は、カメラの画像をこのシステムのJetsonに送ります。';
      button('同意して測定する', () => post('consent', {allow: true}));
      button('セルフチェックだけ行う', () => post('consent', {allow: false}));
      break;
    case 'stress':
      title.textContent = 'カメラで測定中';
      frame('/standby', '待機画面');
      break;
    case 'approach':
      title.textContent = '人物探索・接近';
      frame('/standby', '待機画面');
      break;
    case 'approach_stopping':
      title.textContent = '接近を中止しています';
      break;
    case 'survey':
      title.textContent = 'セルフチェック';
      message.textContent = '画面を選択し、コントローラーで6問に回答して送信してください。';
      if (['error', 'timeout', 'unavailable'].includes(state.stress)) {
        message.textContent = 'カメラ測定を完了できませんでした。' + message.textContent;
      }
      frame('/ui3?id=' + encodeURIComponent(state.id), 'コントローラー版セルフチェック');
      break;
    case 'offer':
      title.textContent = 'ゲームを遊びますか？';
      message.textContent = state.survey_saved ? 'セルフチェックの回答を保存しました。' : 'セルフチェックが完了しました。';
      frame('/game', 'ゲームを選択', true);
      button('今回は終了', () => post('game-choice', {play: false}));
      break;
    case 'game':
      title.textContent = 'ゲーム';
      button('ゲームを終了', () => post('game-end', {}));
      frame('/games/' + encodeURIComponent(state.game), state.game, true);
      break;
    case 'finished':
      frame('/standby', 'ペンギンの待機画面');
      title.textContent = state.survey_completed ? 'セルフチェックが完了しました' : 'チェックを終了しました';
      if (state.approach === 'failed') message.textContent = '機体の到着を確認できませんでした。端末のログを確認してください。';
      if (state.survey_saved) message.textContent = '回答を保存しました。';
      button('新しいチェックを開始', () => post('start', {}));
      break;
  }
  if (!['idle', 'finished', 'game'].includes(state.phase)) button('チェックを中止', () => post('cancel', {}));
  // Pages (standby face, self-check, game selection) fill the screen; the wrapper's own UI stays hidden.
  document.body.classList.toggle('framed', content.childElementCount > 0);
}

async function poll() {
  try {
    const response = await fetch('/api/status', {signal: AbortSignal.timeout(5000)});
    if (!response.ok) throw Error();
    if (!busy) render(await response.json());
    if (error.textContent === connectionError) error.textContent = '';
  } catch {
    error.textContent = connectionError;
  } finally {
    setTimeout(poll, 800);
  }
}

window.addEventListener('message', event => {
  if (event.origin === location.origin && event.source === content.querySelector('iframe')?.contentWindow &&
      event.data?.type === 'survey-sent' && state.phase === 'survey' && event.data.state?.id === state.id) {
    render(event.data.state);
    return;
  }
  if (event.origin !== 'null' || event.source !== content.querySelector('iframe')?.contentWindow) return;
  if (state.phase === 'offer' && event.data?.type === 'mirs-game-selected') {
    const game = event.data.game;
    if (game === null || typeof game === 'string') {
      run(async () => {
        await post('game-choice', {play: game !== null, game});
        if (standalone && game === null) window.close();
      });
    }
  }
  if (state.phase === 'game' && event.data?.type === 'mirs-game-finished') run(() => post('game-end', {}));
});
poll();
