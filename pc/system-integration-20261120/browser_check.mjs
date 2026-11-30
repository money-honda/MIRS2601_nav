// Local integration check using installed Chromium. No hardware/network endpoints.
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { mkdtemp, readdir, readFile } from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import assert from 'node:assert/strict';
import { fileURLToPath } from 'node:url';

const root = path.dirname(fileURLToPath(import.meta.url));
const temp = await mkdtemp(path.join(os.tmpdir(), 'mirs-integration-'));
const chrome = process.env.MIRS_CHROME || 'C:/Program Files/Google/Chrome/Application/chrome.exe';
const server = spawn(process.env.MIRS_PYTHON || 'python',
  ['-X', 'utf8', 'server.py', '--port', '0', '--data-dir', path.join(temp, 'data')],
  {cwd: root, windowsHide: true});
let browser, socket;
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
async function until(read, label) {
  for (let attempt = 0; attempt < 100; attempt++) {
    const value = await read();
    if (value) return value;
    await sleep(150);
  }
  throw Error(label);
}

try {
  let line = '';
  server.stdout.on('data', chunk => line += chunk);
  server.stderr.on('data', chunk => process.stderr.write(chunk));
  const url = await until(() => /http:\/\/127\.0\.0\.1:\d+\//.exec(line)?.[0], 'Server did not start');
  const profile = path.join(temp, 'chrome');
  browser = spawn(chrome, ['--headless=new', '--remote-debugging-port=0', '--no-first-run',
    '--no-default-browser-check', '--disable-background-networking', '--user-data-dir=' + profile, 'about:blank'],
    {windowsHide: true, stdio: 'ignore'});
  const port = await until(async () => {
    try { return (await readFile(path.join(profile, 'DevToolsActivePort'), 'utf8')).split('\n')[0]; }
    catch { return null; }
  }, 'Chromium did not start');
  const list = await (await fetch('http://127.0.0.1:' + port + '/json/list')).json();
  socket = new WebSocket(list.find(target => target.type === 'page').webSocketDebuggerUrl);
  await once(socket, 'open');
  let seq = 0;
  const calls = new Map(), errors = [];
  socket.addEventListener('message', ({data}) => {
    const packet = JSON.parse(data);
    if (packet.method === 'Runtime.exceptionThrown') errors.push(packet.params.exceptionDetails.exception?.description);
    if (packet.id) {
      const cb = calls.get(packet.id);
      calls.delete(packet.id);
      if (packet.error) cb.reject(Error(packet.error.message));
      else cb.resolve(packet.result);
    }
  });
  function send(method, params) {
    const id = ++seq;
    return new Promise((resolve, reject) => {
      calls.set(id, {resolve, reject});
      socket.send(JSON.stringify({id, method, params}));
    });
  }
  async function evaluate(expression) {
    const reply = await send('Runtime.evaluate', {expression, awaitPromise: true, returnByValue: true, userGesture: true});
    if (reply.exceptionDetails) throw Error(reply.exceptionDetails.exception?.description);
    return reply.result.value;
  }
  await send('Runtime.enable');
  await send('Page.navigate', {url});
  await until(() => evaluate("document.querySelector('button')?.textContent === 'チェックを開始'"), 'Start button missing');
  await evaluate("document.querySelector('button').click()");
  await until(() => evaluate(`(() => {
    const doc = document.querySelector('iframe')?.contentWindow;
    return !!doc?.vm?.runtime.getTargetForStage() && doc.document.querySelector('#loading')?.hidden;
  })()`), 'TurboWarp failed to load');
  const meta = await evaluate(`(() => {
    const child = document.querySelector('iframe').contentWindow;
    const schema = JSON.parse(child.document.querySelector('#mirs-survey-schema').textContent);
    const stage = child.vm.runtime.getTargetForStage();
    return { count:stage.variables[schema.answers_id].value.length,
      error:!child.document.querySelector('#error').hidden };
  })()`);
  assert.equal(meta.count, 20);
  assert.equal(meta.error, false);
  function io(key, isDown) {
    return evaluate(`document.querySelector('iframe').contentWindow.vm.postIOData('keyboard', ${JSON.stringify({key, isDown})})`);
  }
  await io('ArrowRight', true);
  await until(() => evaluate(`(() => {
    const child = document.querySelector('iframe').contentWindow;
    const schema = JSON.parse(child.document.querySelector('#mirs-survey-schema').textContent);
    return child.vm.runtime.getTargetForStage().variables[schema.answers_id].value[0] === 2;
  })()`), 'Original Scratch answer editing did not run');
  await io('ArrowRight', false);
  await evaluate(`(() => {
    const child = document.querySelector('iframe').contentWindow;
    const schema = JSON.parse(child.document.querySelector('#mirs-survey-schema').textContent);
    const stage = child.vm.runtime.getTargetForStage();
    stage.lookupVariableByNameAndType('sel', '').value = 20;
  })()`);
  await sleep(200);
  await io(' ', true);
  await sleep(150);
  await io(' ', false);
  await sleep(450);
  const unfilled = await (await fetch(url + 'api/status')).json();
  assert.equal(unfilled.survey_completed, false);
  await evaluate(`(() => {
    const child = document.querySelector('iframe').contentWindow;
    const schema = JSON.parse(child.document.querySelector('#mirs-survey-schema').textContent);
    const stage = child.vm.runtime.getTargetForStage();
    // Populate known VM values to test the storage connection with no physical controller.
    stage.variables[schema.answers_id].value = Array.from({length:20}, (_, i) => i % 4);
  })()`);
  await io(' ', true);
  await until(() => evaluate("document.querySelector('h1')?.textContent === 'セルフチェックが完了しました'"), 'Survey did not complete');
  const file = (await readdir(path.join(temp, 'data'))).find(name => name.endsWith('.json'));
  const record = JSON.parse(await readFile(path.join(temp, 'data', file), 'utf8'));
  assert.equal(Object.hasOwn(record, 'survey'), false);
  assert.equal(record.survey_completed, true);
  assert.equal(record.approach, 'simulated');
  assert.equal(Object.hasOwn(record, 'voice'), false);
  assert.deepEqual(errors, []);
  console.log('Chromium: UI3 opened without an audio step. The 20-question submission completed without storing responses.');
} finally {
  socket?.close();
  browser?.kill();
  server.kill();
}
