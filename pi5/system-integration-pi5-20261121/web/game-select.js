'use strict';
(() => {
  const games = new Map([
    ['reversi', 'Reversi'],
    ['tetris', 'Tetrinu'],
    ['mario', 'Morio'],
    ['ping', 'Ping'],
    ['minesweeper', 'Mine'],
    ['mochi', 'mochi']
  ]);
  window.addEventListener('gameselected', ({detail}) => {
    const game = detail.play ? games.get(detail.game) : null;
    if (game !== undefined) {
      parent.postMessage({type: 'mirs-game-selected', game}, location.origin);
    }
  });
})();
