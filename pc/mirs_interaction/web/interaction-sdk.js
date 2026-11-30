/* Load this from the registered HTML. Context is fixed when the page opens. */
(() => {
  const query = new URLSearchParams(location.search);
  const context = {session_id:query.get('mirs_session'),stage_token:query.get('mirs_stage')};
  async function send(operation, payload) {
    if (!context.session_id || !context.stage_token) throw new Error('対話フローの画面から開いてください');
    const auth = await (await fetch('/api/token',{cache:'no-store'})).json();
    const response = await fetch('/api/' + operation,{method:'POST',headers:{'Content-Type':'application/json','X-MIRS-Token':auth.token},body:JSON.stringify({...payload,...context})});
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '送信できませんでした');
    return result;
  }
  window.MIRSInteraction = Object.freeze({
    submitSurvey: answers => send('survey',{answers}),
    finishGame: result => send('game-finished',{result}),
  });
})();
