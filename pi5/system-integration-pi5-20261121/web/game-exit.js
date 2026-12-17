(() => {
  const params = new URLSearchParams(location.search);
  const id = params.get('id');
  if (!id) return;

  const exit = document.createElement('button');
  exit.type = 'button';
  exit.textContent = '体験を終了';
  exit.style.cssText = 'position:fixed;top:12px;right:12px;z-index:2147483647;padding:8px 12px';
  let finishing = false;
  let endingFromGame = false;
  async function finish(returnToList = false) {
    if (finishing) return;
    finishing = true;
    exit.disabled = true;
    try {
      const response = await fetch(returnToList ? '/api/game-return' : '/api/game-end', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({id}),
      });
      if (!response.ok && response.status !== 409) throw new Error('Could not finish');
      if (returnToList || params.get('standalone') !== '1') {
        location.replace(params.get('kiosk') === '1' ? '/?kiosk=1' :
                         params.get('standalone') === '1' ? '/?standalone=1' : '/');
      }
    } catch {
      exit.textContent = returnToList ? '一覧に戻る操作を再試行' : '終了に失敗しました。再試行';
      exit.onclick = () => finish(returnToList);
      finishing = false;
      exit.disabled = false;
    }
  }
  window.addEventListener('mirs-game-exit', () => finish(true));
  exit.onclick = () => finish();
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
