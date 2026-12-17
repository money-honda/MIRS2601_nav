'use strict';
(() => {
  const id = new URLSearchParams(location.search).get('id');
  if (!id || !/^[a-f0-9]{32}$/.test(id)) return;

  async function submit() {
    // The HTML asks about relaxation before tension. The server expects the reverse order.
    const choices = window.surveyResult.answers;
    const answers = [0, 1, 3, 2, 4, 5].map(index => choices[index] + 1);
    try {
      const response = await fetch('/api/survey', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({id, answers}),
        signal: AbortSignal.timeout(8000)
      });
      if (!response.ok) throw new Error('Could not save survey');
      const state = await response.json();
      window.parent.postMessage({type: 'survey-sent', state}, location.origin);
    } catch {
      window.dispatchEvent(new Event('survey-error'));
    }
  }
  window.addEventListener('survey-done', submit);
})();
