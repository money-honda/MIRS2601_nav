'use strict';
(() => {
  const games = new Map([
    ['リバーシ', 'Reversi'],
    ['パズル', 'Tetrinu'],
    ['森尾', 'Morio'],
    ['PING', 'Ping'],
    ['マインスイーパー', 'Mine'],
    ['ミニゲーム拒否', null]
  ]);
  const timer = setInterval(() => {
    const stage = window.vm?.runtime.getTargetForStage();
    const answer = stage?.variables['En{gT.r46VxwL/SG|5yu'];
    if (!games.has(answer?.value)) return;
    const game = games.get(answer.value);
    answer.value = '-';
    parent.postMessage({type: 'mirs-game-selected', game}, location.origin);
  }, 50);
  window.addEventListener('pagehide', () => clearInterval(timer));
})();
