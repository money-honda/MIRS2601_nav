"""ROS 2 node: send face crops to the stress server and publish a verdict per window.

Server: https://github.com/maki235719/MIRS2601_mental-detect (stress_server.py)
publish: /stress/result  std_msgs/String  JSON {session, person, since, stamp, mean, samples, high}
parameters: url, ca_file, camera_port, window_sec, threshold, min_samples, parallel   env: STRESS_TOKEN
url must be https:// (see stress_server_tls.py), or http://127.0.0.1 through an SSH tunnel.
"""
import http.client
import json
import math
import os
import ssl
import threading
import time
import uuid
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, build_opener

HTTP = build_opener(ProxyHandler({}))
WINDOW_SEC = 1.8  # verdict this long after the first frame was captured (team target: within 2s)
INTERVAL = .1     # about 10 fps, as the server expects
TIMEOUT = 1.0  # give up on a stalled upload before it costs the window (a 1 s outlier was seen; 2 s verdict target)


class StressWindow:
    """Mean score of one person's frames, closed by the clock window_sec after the first capture.

    Replies from parallel uploads may arrive in any order.
    """

    def __init__(self, window_sec, threshold, min_samples):
        self.window_sec, self.threshold, self.min_samples = window_sec, threshold, min_samples
        self.identity = self.since = None
        self.scores = []

    def open(self, identity, stamp):
        """A frame is being sent: start a window unless this person already has one."""
        if identity != self.identity or self.since is None:
            self.identity, self.since, self.scores = identity, stamp, []

    def add(self, identity, stamp, score):
        if (identity == self.identity and self.since is not None and stamp >= self.since
                and type(score) in (int, float) and math.isfinite(score) and 0 <= score <= 100):
            self.scores.append((stamp, score))

    def close(self, now):
        """None while open, False if too few scores arrived in time, otherwise the verdict."""
        if self.since is None or now - self.since < self.window_sec:
            return None
        since, self.since = self.since, None
        if len(self.scores) < self.min_samples:
            return False
        mean = sum(score for _, score in self.scores) / len(self.scores)
        return dict(session=self.identity[0], person=self.identity[1], since=since,
                    stamp=max(stamp for stamp, _ in self.scores),
                    mean=round(mean, 1), samples=len(self.scores), high=mean >= self.threshold)


def check_url(url):
    """Face images and the token must not cross the network in clear text."""
    parts = urlsplit(url)
    if parts.scheme == 'https' and parts.hostname:
        return url
    if parts.scheme == 'http' and parts.hostname in ('127.0.0.1', 'localhost'):
        return url
    raise ValueError('評価サーバーのURLは https:// (SSH転送を使う場合は http://127.0.0.1) にしてください')


class StressServer:
    """One kept-alive connection (no proxy, verified TLS); ca_file trusts a self-signed certificate."""

    def __init__(self, url, ca_file=''):
        parts = urlsplit(url)
        if parts.scheme == 'https':
            context = ssl.create_default_context(cafile=ca_file or None)
            self.connection = http.client.HTTPSConnection(parts.hostname, parts.port, timeout=TIMEOUT, context=context)
        else:
            self.connection = http.client.HTTPConnection(parts.hostname, parts.port, timeout=TIMEOUT)
        self.path = (parts.path or '/') + ('?' + parts.query if parts.query else '')

    def post(self, body, headers):
        """Return the reply body. Any failure drops the connection; the next call reconnects."""
        try:
            self.connection.request('POST', self.path, body, headers)
            response = self.connection.getresponse()
            data = response.read(8192)
            if response.status != 200 or response.read(1):
                raise OSError(f'HTTP Error {response.status}: {response.reason}')
        except (OSError, http.client.HTTPException) as error:
            self.connection.close()
            if isinstance(error, OSError):
                raise
            raise OSError(f'評価サーバーの応答が不正です: {error!r}') from error
        return data


def fetch(camera_port, last_stamp):
    """Return a new face crop as (identity, stamp, jpeg), or None if it was already taken."""
    with HTTP.open(f'http://{os.environ.get("MIRS_CAMERA_HOST") or "127.0.0.1"}:{camera_port}/face.jpg', timeout=1) as response:
        stamp = float(response.headers['X-Stamp'])
        if stamp == last_stamp:
            return None
        identity = response.headers['X-Session'], response.headers['X-Person']
        return identity, stamp, response.read(1_000_001)


def upload(server, token, run_id, frame):
    """Post one face crop and return its score (None while the server cannot score it)."""
    _, stamp, jpeg = frame
    headers = {'Content-Type': 'image/jpeg', 'X-Timestamp': repr(stamp), 'X-Session-ID': run_id}
    if token:
        headers['X-Token'] = token
    return json.loads(server.post(jpeg, headers)).get('score')


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init()
    node = Node('stress_eval')
    get = lambda name, default: node.declare_parameter(name, default).value
    url = check_url(get('url', 'http://127.0.0.1:8000/'))
    ca_file = get('ca_file', '')
    port = get('camera_port', 8786)
    window = StressWindow(get('window_sec', WINDOW_SEC), get('threshold', 66.0), get('min_samples', 3))
    parallel = get('parallel', 5)  # one slow upload must not starve the 1.8 s window
    publisher = node.create_publisher(String, '/stress/result', 10)
    stop = threading.Event()
    pace, lock = threading.Lock(), threading.Lock()
    taken = dict(stamp=None, next=0.)
    run_id, token = uuid.uuid4().hex, os.environ.get('STRESS_TOKEN')

    def worker():
        server = StressServer(url, ca_file)  # one kept-alive connection per worker
        while not stop.is_set():
            try:
                with pace:  # frames are taken one at a time, in capture order
                    stop.wait(max(0., taken['next'] - time.monotonic()))
                    taken['next'] = time.monotonic() + INTERVAL
                    frame = fetch(port, taken['stamp'])
                    if frame is None:
                        continue
                    identity, stamp, _ = frame
                    taken['stamp'] = stamp
                    with lock:
                        window.open(identity, stamp)
                score = upload(server, token, run_id, frame)
                with lock:
                    window.add(identity, stamp, score)
                node.get_logger().info(f'score={score}', throttle_duration_sec=2.0)
            except (OSError, ValueError, KeyError, TypeError) as error:
                # 503 from /face.jpg is normal while nobody is in view.
                node.get_logger().warn(f'評価待ち: {error}', throttle_duration_sec=5.0)
                if not isinstance(error, TimeoutError):  # a timeout has already waited
                    stop.wait(.5)

    def decide():  # on a timer, so a slow upload cannot delay the verdict
        with lock:
            verdict = window.close(time.time())
        if verdict:
            publisher.publish(String(data=json.dumps(verdict)))
            node.get_logger().info(f'ストレス判定: {verdict}')
        elif verdict is False:
            node.get_logger().warn('時間内の評価が足りず判定できません', throttle_duration_sec=5.0)

    node.create_timer(.05, decide)
    threads = [threading.Thread(target=worker, daemon=True) for _ in range(parallel)]
    for thread in threads:
        thread.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        stop.set()
        for thread in threads:
            thread.join(3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
