(() => {
  const id = new URLSearchParams(location.search).get('id');
  if (!id) return;

  const exit = document.createElement('button');
  exit.type = 'button';
  exit.textContent = '体験を終了';
  exit.style.cssText = 'position:fixed;top:12px;right:12px;z-index:2147483647;padding:8px 12px';
  exit.addEventListener('click', async () => {
    exit.disabled = true;
    try {
      const response = await fetch('/api/game-end', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({id}),
      });
      if (!response.ok && response.status !== 409) throw new Error('Could not finish');
      location.replace(new URLSearchParams(location.search).get('kiosk') === '1' ? '/?kiosk=1' : '/');
    } catch {
      exit.textContent = '終了に失敗しました。再試行';
      exit.disabled = false;
    }
  });
  document.body.append(exit);
})();
