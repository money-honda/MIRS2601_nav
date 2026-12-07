"""Return to the startup pose through the existing navigation gateway (make up starts it on port 8767)."""
import json
import math
import time
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

NAV = 'http://127.0.0.1:8767'
HTTP = build_opener(ProxyHandler({}))
POSITION_TOLERANCE = .25  # m: closer than this, only the heading is corrected
# ponytail: the gateway's rotation is timed, not measured, so it is repeated with map-pose feedback
HEADING_TOLERANCE = math.radians(10)
HEADING_TRIES = 3


def call(op, body=None):
    request = Request(f'{NAV}/{op}') if body is None else Request(
        f'{NAV}/{op}', data=json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
    try:
        with HTTP.open(request, timeout=5) as response:
            return json.loads(response.read(1 << 20))
    except HTTPError as error:  # 409/400 carry the reason as JSON
        try:
            reply = json.loads(error.read(65536))
        except ValueError:
            reply = {}
        raise RuntimeError(reply.get('error') or f'ナビが{op}を受け付けません({error.code})') from error


def pose():
    current = call('status').get('pose')
    if not current:
        raise RuntimeError('ナビから機体の位置を取得できません')
    return current


def wait_pose(seconds=30.):
    """The startup pose, waiting for mapping to localize after make up."""
    deadline = time.monotonic() + seconds
    while True:
        try:
            return pose()
        except (OSError, ValueError, RuntimeError):
            if time.monotonic() >= deadline:
                raise
            time.sleep(1)


def move(body, done):
    """One preview -> start -> heartbeat run; the gateway stops by itself if heartbeats stop."""
    plan = call('preview', body)
    run = call('start', {'plan_id': plan['plan_id']})
    seq = 0
    while True:
        time.sleep(.5)
        status = call('status')
        if not status.get('active'):
            break
        call('heartbeat', {'run_id': run['run_id'], 'lease': run['lease'], 'seq': seq})
        seq += 1
    if status.get('state') != done:
        raise RuntimeError('初期位置へ戻れませんでした: ' + str(status.get('message')))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def go_home(home):
    current = pose()
    if math.dist((current['x'], current['y']), (home['x'], home['y'])) > POSITION_TOLERANCE:
        move({'x': home['x'], 'y': home['y']}, 'arrived')
    for _ in range(HEADING_TRIES):
        error = wrap(home['a'] - pose()['a'])
        if abs(error) <= HEADING_TOLERANCE:
            return
        move({'rotation_deg': round(math.degrees(error), 1)}, 'rotation_complete')  # positive = left (CCW)
    raise RuntimeError(f'初期の向きに合わせきれませんでした(残り{math.degrees(error):.0f}°)')
