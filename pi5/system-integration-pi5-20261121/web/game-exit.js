(() => {
  const id = new URLSearchParams(location.search).get('id');
  if (!id) return;

  const menu = new URLSearchParams(location.search).get('kiosk') === '1' ? '/?kiosk=1' : '/';
  async function startTimer() {
    try {
      const response = await fetch('/api/game-start', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({id}),
        signal: AbortSignal.timeout(5000),
      });
      if (response.status === 409) return location.replace(menu);
      if (!response.ok) throw new Error('Could not start game timer');
      const {deadline} = await response.json();
      window.setTimeout(() => location.replace(menu), Math.max(0, deadline * 1000 - Date.now()));
    } catch {
      window.setTimeout(startTimer, 1000);
    }
  }
  if (document.readyState === 'complete') startTimer();
  else window.addEventListener('load', startTimer, {once: true});

  const exit = document.createElement('button');
  exit.type = 'button';
  exit.textContent = '体験を終了';
  exit.style.cssText = 'position:fixed;top:12px;right:12px;z-index:2147483647;padding:8px 12px';
  let finishing = false;
  let endingFromGame = false;
  async function finish() {
    if (finishing) return;
    finishing = true;
    exit.disabled = true;
    try {
      const response = await fetch('/api/game-end', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({id}),
      });
      if (!response.ok && response.status !== 409) throw new Error('Could not finish');
      location.replace(menu);
    } catch {
      exit.textContent = '終了に失敗しました。再試行';
      finishing = false;
      exit.disabled = false;
    }
  }
  exit.addEventListener('click', finish);
  document.body.append(exit);

  const timer = window.setInterval(() => {
    if (finishing || endingFromGame) return;
    const stage = window.vm?.runtime?.getTargetForStage();
    const flag = Object.values(stage?.variables ?? {}).find(
      (variable) => variable.type === '' && variable.name === 'ゲーム終了',
    );
    if (flag?.value !== 1 && flag?.value !== '1') return;
    endingFromGame = true;
    window.clearInterval(timer);
    finish();
  }, 100);
})();
