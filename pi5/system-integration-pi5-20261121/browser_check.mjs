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
  const survey = "document.querySelector('#content iframe')?.contentDocument";
  await until(() => evaluate(`!!${survey}?.querySelector('[data-act="start"]')`), 'Survey did not open');
  await evaluate(`${survey}.querySelector('[data-act="start"]').click()`);
  for (let i = 0; i < 6; i++) {
    await evaluate(`${survey}.querySelector('[data-i="${i % 4}"]').click()`);
  }
  const status = async () => (await fetch(url + 'api/status')).json();
  assert.equal((await status()).survey_completed, false);
  await evaluate(`${survey}.querySelector('button.opt').click()`);
  await until(async () => (await status()).phase === 'offer', 'Survey did not complete');
  await until(() => evaluate("document.querySelector('#content iframe')?.getAttribute('src') === '/game'"), 'Game menu missing');
  const file = (await readdir(path.join(temp, 'data'))).find(name => name.endsWith('.json'));
  const record = JSON.parse(await readFile(path.join(temp, 'data', file), 'utf8'));
  assert.equal(Object.hasOwn(record, 'survey'), false);
  assert.equal(record.survey_completed, true);
  assert.equal(record.approach, 'simulated');
  assert.equal(Object.hasOwn(record, 'voice'), false);
  assert.deepEqual(errors, []);
  console.log('Chromium: Six answers confirmed and game menu opened without storing individual answers.');
} finally {
  socket?.close();
  browser?.kill();
  server.kill();
}
