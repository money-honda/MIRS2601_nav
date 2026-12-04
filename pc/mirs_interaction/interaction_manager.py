"""Flow: move -> analyze -> survey -> offer -> optional game -> finished."""
import copy
import json
import threading
import time
import uuid
from urllib.parse import urlencode, quote
from navigation_client import Cancelled, validate_goal


TERMINAL = {'idle', 'finished', 'cancelled', 'error'}


class Conflict(ValueError):
    pass


class InteractionManager:
    def __init__(self, config, navigator, analyzer, store):
        self.config, self.navigator, self.analyzer, self.store = config, navigator, analyzer, store
        self.lock = threading.RLock()
        self.record = {'state': 'idle', 'session_id': None, 'message': '準備ができたら開始してください'}
        self.cancel_event = threading.Event()
        self.worker = None
        self.last_heartbeat = 0
        self.closed = threading.Event()
        self.watchdog = threading.Thread(target=self._watchdog, daemon=True)
        self.watchdog.start()

    def _save(self):
        self.record['updated_at'] = time.time()
        if self.record.get('session_id'):
            self.store.save(self.record)

    def _state(self, state, message):
        self.record.update(state=state, message=message, stage_token=uuid.uuid4().hex)
        self._save()

    def snapshot(self):
        with self.lock:
            data = copy.deepcopy(self.record)
            data['mode'] = self.config['mode']
            data['games'] = [{k: g.get(k, '') for k in ('id', 'title', 'description')} for g in self.config['games']]
            html = None
            if data['state'] == 'survey':
                html = self.config['survey_html']
            elif data['state'] == 'game':
                html = next(g['html'] for g in self.config['games'] if g['id'] == data['game_id'])
            data['content_url'] = ('/content/' + quote(html, safe='/') + '?' + urlencode({
                'mirs_session': data['session_id'], 'mirs_stage': data['stage_token']})) if html else None
            return data

    def _session(self, session_id):
        if not session_id or session_id != self.record.get('session_id'):
            raise Conflict('別のセッションです。画面を開き直してください')

    def heartbeat(self, session_id):
        with self.lock:
            self._session(session_id)
            self.last_heartbeat = time.monotonic()

    def start(self, goal):
        goal = validate_goal(goal)
        with self.lock:
            if self.record['state'] not in TERMINAL or self.worker and self.worker.is_alive():
                raise Conflict('実行中の処理を終了してから開始してください')
            self.cancel_event = threading.Event()
            self.last_heartbeat = time.monotonic()
            self.record = {'session_id': uuid.uuid4().hex, 'created_at': time.time(), 'mode': self.config['mode'],
                           'goal': goal, 'analysis': None, 'survey': None, 'game_id': None, 'game_result': None}
            self._state('moving', '目的地へ移動しています' if self.config['mode'] == 'live' else '模擬移動を確認しています')
            session_id = self.record['session_id']
            self.worker = threading.Thread(target=self._run, args=(session_id,), daemon=True)
            self.worker.start()
            return self.snapshot()

    def _check(self):
        if self.cancel_event.is_set() or self.closed.is_set():
            raise Cancelled('処理を中止しました')

    def _run(self, session_id):
        try:
            result = self.navigator.navigate(self.record['goal'], self._check, self.config['navigation_timeout_s'])
            self._check()
            with self.lock:
                self._session(session_id)
                self._check()
                self.record['navigation'] = result
                self._state('analyzing', 'カメラで測定しています' if self.config['mode'] == 'live' else '模擬の測定値で流れを確認しています')
            output = self.store.directory(session_id) / 'analysis'
            output.mkdir(exist_ok=True)
            analysis = self.analyzer.analyze(output, self._check)
            self._check()
            with self.lock:
                self._session(session_id)
                self._check()
                self.record['analysis'] = analysis
                self._state('survey', 'アンケートに回答してください')
        except Cancelled:
            with self.lock:
                self._state('cancelled', '処理を中止しました')
        except Exception as exc:
            with self.lock:
                self._state('error', str(exc))

    def _callback(self, session_id, token, state):
        self._session(session_id)
        if self.record['state'] != state or token != self.record.get('stage_token'):
            raise Conflict('この画面の受付は終了しています')

    def submit_survey(self, session_id, token, answers):
        if not isinstance(answers, dict) or len(json.dumps(answers, ensure_ascii=False, allow_nan=False)) > 32000:
            raise ValueError('アンケート回答は32KB以内のJSONオブジェクトです')
        with self.lock:
            self._callback(session_id, token, 'survey')
            self.record['survey'] = copy.deepcopy(answers)
            ids = [g['id'] for g in self.config['games']]
            preference = answers.get('preferred_game_id')
            self.record['recommended_game_id'] = preference if preference in ids else ids[0]
            self._state('offering', 'このゲームはいかがですか？')
            return self.snapshot()

    def decide(self, session_id, token, play, game_id=None):
        if type(play) is not bool:
            raise ValueError('playはtrueまたはfalseです')
        with self.lock:
            self._callback(session_id, token, 'offering')
            if play:
                if game_id not in [g['id'] for g in self.config['games']]:
                    raise ValueError('登録済みのゲームを選んでください')
                self.record['accepted_game'] = True
                self.record['game_id'] = game_id
                self._state('game', 'ゲームをお楽しみください')
            else:
                self.record['accepted_game'] = False
                self._state('finished', 'ご協力ありがとうございました')
            return self.snapshot()

    def finish_game(self, session_id, token, result):
        if not isinstance(result, dict) or len(json.dumps(result, allow_nan=False)) > 32000:
            raise ValueError('ゲーム結果は32KB以内のJSONオブジェクトです')
        with self.lock:
            self._callback(session_id, token, 'game')
            self.record['game_result'] = copy.deepcopy(result)
            self._state('finished', 'ご参加ありがとうございました')
            return self.snapshot()

    def cancel(self, session_id):
        with self.lock:
            self._session(session_id)
            if self.record['state'] in TERMINAL:
                return
            self.cancel_event.set()
            if self.worker and self.worker.is_alive():
                self._state('cancelling', '中止・停止を確認しています')
            else:
                self._state('cancelled', '処理を中止しました')

    def _watchdog(self):
        while not self.closed.wait(.2):
            with self.lock:
                if self.record['state'] not in TERMINAL and time.monotonic() - self.last_heartbeat > self.config['heartbeat_timeout_s']:
                    self.cancel(self.record['session_id'])

    def close(self):
        self.closed.set()
        with self.lock:
            if self.record.get('session_id'):
                self.cancel(self.record['session_id'])
        if self.worker:
            self.worker.join(timeout=10)
        self.watchdog.join(timeout=1)
