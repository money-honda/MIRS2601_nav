"""ROS 2 node: send face crops to the stress server and publish a verdict per window.

Server: https://github.com/maki235719/MIRS2601_mental-detect (stress_server.py)
publish: /stress/result  std_msgs/String  JSON {session, person, stamp, mean, samples, high}
parameters: url, camera_port, window_sec, threshold, min_samples   env: STRESS_TOKEN
"""
import json
import math
import os
import threading
import uuid
from urllib.request import ProxyHandler, Request, build_opener

HTTP = build_opener(ProxyHandler({}))
MAX_GAP = 3.0  # seconds without a sent frame restarts the window


class StressWindow:
    """Mean score of one person over window_sec, counted from the first score."""

    def __init__(self, window_sec, threshold, min_samples):
        self.window_sec, self.threshold, self.min_samples = window_sec, threshold, min_samples
        self.identity = self.last = None
        self.clear()

    def clear(self):
        self.since = None
        self.scores = []

    def feed(self, identity, stamp, score):
        if identity != self.identity or not 0 < stamp - self.last <= MAX_GAP:
            self.clear()
        self.identity, self.last = identity, stamp
        if type(score) not in (int, float) or not math.isfinite(score) or not 0 <= score <= 100:
            return None  # server is still learning the baseline, or sees no face
        if self.since is None:
            self.since = stamp
        self.scores.append(score)
        if stamp - self.since < self.window_sec:
            return None
        count, mean = len(self.scores), sum(self.scores) / len(self.scores)
        self.clear()
        if count < self.min_samples:
            return None
        return dict(session=identity[0], person=identity[1], stamp=stamp,
                    mean=round(mean, 1), samples=count, high=mean >= self.threshold)


def send(camera_port, url, token, run_id, last_stamp):
    """Fetch a new face crop and post it. Returns (identity, stamp, score) or None."""
    with HTTP.open(f'http://127.0.0.1:{camera_port}/face.jpg', timeout=1) as response:
        stamp = float(response.headers['X-Stamp'])
        if stamp == last_stamp:
            return None
        session, person = response.headers['X-Session'], response.headers['X-Person']
        jpeg = response.read(1_000_001)
    headers = {'Content-Type': 'image/jpeg', 'X-Timestamp': repr(stamp), 'X-Session-ID': run_id}
    if token:
        headers['X-Token'] = token
    with HTTP.open(Request(url, jpeg, headers), timeout=15) as response:
        result = json.loads(response.read(8192))
    return (session, person), stamp, result.get('score')


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init()
    node = Node('stress_eval')
    get = lambda name, default: node.declare_parameter(name, default).value
    url = get('url', 'http://127.0.0.1:8000/')
    port = get('camera_port', 8786)
    window = StressWindow(get('window_sec', 20.0), get('threshold', 66.0), get('min_samples', 8))
    publisher = node.create_publisher(String, '/stress/result', 10)
    stop = threading.Event()

    def worker():
        run_id, token, last = uuid.uuid4().hex, os.environ.get('STRESS_TOKEN'), None
        while not stop.is_set():
            try:
                sent = send(port, url, token, run_id, last)
                if sent is not None:
                    identity, last, score = sent
                    node.get_logger().info(f'score={score} 採取済み={len(window.scores)}', throttle_duration_sec=2.0)
                    verdict = window.feed(identity, last, score)
                    if verdict:
                        publisher.publish(String(data=json.dumps(verdict)))
                        node.get_logger().info(f'ストレス判定: {verdict}')
            except (OSError, ValueError, KeyError, TypeError) as error:
                # 503 from /face.jpg is normal while nobody is in view.
                node.get_logger().warn(f'評価待ち: {error}', throttle_duration_sec=5.0)
                stop.wait(.5)
            stop.wait(.1)

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        stop.set()
        thread.join(2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
