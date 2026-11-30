"""Adapter for the existing localhost:8767 gateway. No ROS publishers here."""
import json
import math
import time
import urllib.error
import urllib.request


class Cancelled(Exception):
    pass


class NavigationError(RuntimeError):
    def __init__(self, message, uncertain=False):
        super().__init__(message)
        self.uncertain = uncertain


def validate_goal(goal):
    if not isinstance(goal, dict) or any(type(goal.get(k)) not in (int, float) or not math.isfinite(goal[k]) for k in ('x', 'y')):
        raise ValueError('目的地のx・yには有限の数値を指定してください')
    return {k: float(goal[k]) for k in ('x', 'y')}


class NavigationClient:
    def __init__(self, base_url, timeout=2.0):
        self.base_url = base_url.rstrip('/')
        self.timeout = timeout

    def request(self, operation, body=None):
        req = urllib.request.Request(self.base_url + '/' + operation,
              data=None if body is None else json.dumps(body, allow_nan=False).encode(),
              headers={} if body is None else {'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as response:
                data = json.load(response)
        except urllib.error.HTTPError as exc:
            try:
                message = json.load(exc).get('error', str(exc))
            except (ValueError, AttributeError):
                message = str(exc)
            raise NavigationError(message) from exc
        except (OSError, ValueError) as exc:
            raise NavigationError(f'走行APIに接続できません: {exc}', uncertain=operation == 'start') from exc
        if not isinstance(data, dict) or data.get('ok') is False:
            raise NavigationError(data.get('error', '走行APIの応答が不正です') if isinstance(data, dict) else '走行APIの応答が不正です')
        return data

    @staticmethod
    def fresh(status):
        updated = status.get('updated_at')
        return (type(updated) in (int, float) and math.isfinite(updated)
                and -.5 <= time.time() - updated < 3 and status.get('guard_fresh') is True)

    def navigate(self, goal, check_cancelled, timeout=120):
        goal = validate_goal(goal)
        check_cancelled()
        before = self.request('status')
        if before.get('active') is not False or not self.fresh(before):
            raise NavigationError('走行中、または走行状態の更新を確認できません')
        plan = self.request('preview', goal)
        check_cancelled()
        run = None
        owned = False
        start_attempted = False
        try:
            try:
                run = self.request('start', {'plan_id': plan['plan_id']})
            except NavigationError as exc:
                start_attempted = exc.uncertain
                raise
            start_attempted = True
            owned = True
            run_id, lease = run['run_id'], run['lease']
            seq = 0
            seen_own_run = False
            startup_deadline = time.monotonic() + 3
            arrival_since = None
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                check_cancelled()
                status = self.request('status')
                if not self.fresh(status):
                    raise NavigationError('走行状態または停止ガードの情報が古いため中止します')
                if status.get('active'):
                    if status.get('run_id') != run_id:
                        raise NavigationError('別の走行に切り替わったため中止します')
                    seen_own_run = True
                    arrival_since = None
                    self.request('heartbeat', {'run_id': run_id, 'lease': lease, 'seq': seq})
                    seq += 1
                elif seen_own_run:
                    if status.get('state') != 'arrived':
                        raise NavigationError(status.get('message', '移動が中止されました'))
                    target = status.get('goal')
                    if not isinstance(target, list) or len(target) != 2 or math.dist(target, [goal['x'], goal['y']]) > .001:
                        raise NavigationError('到着した目的地が一致しません')
                    requested = status.get('requested_linear_mps')
                    if type(requested) not in (int, float) or not math.isfinite(requested) or abs(requested) > 1e-6:
                        raise NavigationError('停止指令を確認できません')
                    if arrival_since is None:
                        arrival_since = time.monotonic()
                    # The current gateway emits zero for .7s after finish().
                    if time.monotonic() - arrival_since >= .8:
                        return {'goal': goal, 'arrived': True, 'stop_command_confirmed': True, 'simulated': False}
                elif time.monotonic() >= startup_deadline:
                    raise NavigationError('今回開始した走行の状態を確認できませんでした')
                time.sleep(.2)
            raise NavigationError('移動の制限時間を超えました')
        finally:
            if start_attempted:
                # Avoid stopping a different owner's newer run.
                try:
                    current = self.request('status')
                    same_run = run and current.get('run_id') == run.get('run_id')
                    uncertain_start = not owned and current.get('goal') == [goal['x'], goal['y']]
                    if current.get('active') and (same_run or uncertain_start):
                        self.request('stop', {})
                except NavigationError:
                    # The gateway's own heartbeat watchdog also remains active.
                    pass


class DemoNavigation:
    def navigate(self, goal, check_cancelled, timeout=120):
        goal = validate_goal(goal)
        for _ in range(5):
            check_cancelled()
            time.sleep(.06)
        return {'goal': goal, 'arrived': True, 'stop_command_confirmed': True, 'simulated': True}
