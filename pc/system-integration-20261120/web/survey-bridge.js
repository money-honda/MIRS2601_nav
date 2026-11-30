'use strict';
(() => {
  const schema = JSON.parse(document.getElementById('mirs-survey-schema').textContent);
  const id = new URL(location.href).searchParams.get('id');
  if (!id || !/^[a-f0-9]{32}$/.test(id)) return;
  const pending = '回答を送信しています…';
  let submitting = false;
  let saved = false;
  const timer = setInterval(async () => {
    const stage = window.vm?.runtime.getTargetForStage();
    const notice = stage?.variables[schema.notice_id];
    if (saved || submitting || notice?.value !== schema.success) return;
    const entries = stage.variables[schema.answers_id]?.value;
    if (!Array.isArray(entries) || entries.length !== schema.question_count) return;
    // Scratch uses 0…3 and 1.5 for unanswered. The stored answers use 1…4.
    if (!entries.every(value => [0, 1, 2, 3, '0', '1', '2', '3'].includes(value))) {
      notice.value = '未回答の項目があります。';
      return;
    }
    submitting = true;
    notice.value = pending;
    try {
      const response = await fetch('/api/survey', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({id, answers: entries.map(value => Number(value) + 1)}),
        signal: AbortSignal.timeout(8000)
      });
      if (!response.ok) throw Error();
      saved = true;
      notice.value = schema.success;
      clearInterval(timer);
    } catch {
      notice.value = '送信できませんでした。もう一度送信してください。';
    } finally {
      submitting = false;
    }
  }, 100);
})();
