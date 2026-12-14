"""Bounded, latest-frame-only inference; no queued video or disk recording."""
import threading
import time


class LatestDetection:
    def __init__(self):
        self.condition = threading.Condition()
        self.generation = 0
        self.pending = None
        self.result = None
        self.closed = False

    def submit(self, frame, captured, stamp=None):
        with self.condition:
            self.pending = (self.generation, frame, captured, stamp)
            self.condition.notify()

    def reset(self):
        with self.condition:
            self.generation += 1
            self.pending = self.result = None

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.condition:
            result = self.result
            if result is None:
                return [], None, 0., 0.
            people, captured, inference_ms, fps = result
            age = now-captured
            return (people if 0 <= age <= 5. else []), age, inference_ms, fps  # loosened for field test (H4)

    def run(self, detector, on_error, on_result=None):
        previous = None
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.pending is not None)
                if self.closed:
                    return
                generation, frame, captured, stamp = self.pending
                self.pending = None
            try:
                started = time.monotonic()
                people = detector.detect(frame)
                finished = time.monotonic()
                fps = 0. if previous is None else 1/max(.001,finished-previous)
                previous = finished
                with self.condition:
                    if generation == self.generation and not self.closed:
                        self.result = (people, captured, (finished-started)*1000, fps)
                        if on_result is not None:
                            on_result(people,captured,stamp,(finished-started)*1000,fps)
            except Exception as error:
                with self.condition:
                    if generation == self.generation:
                        self.result = None
                on_error(error)
                time.sleep(.1)
