"""Bounded, best-effort navigation evidence. Never publishes or changes motion."""
import datetime
import json
import math
import time
from pathlib import Path


def json_safe(value):
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): json_safe(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [json_safe(v) for v in value]
    return value


class NavigationTrace:
    def __init__(self, directory, max_bytes=2*1024*1024):
        self.directory = Path(directory)
        self.max_bytes = max_bytes
        self.path = self.directory / ('navigation-events-' + datetime.date.today().isoformat() + '.jsonl')
        self.previous = self.directory / 'navigation-events.previous.jsonl'
        self.signature = None
        self.last_at = None
        self.was_active = False
        self.errors = 0

    def record(self, snapshot, guard, live=None, scan_stamp=None, now=None):
        """Log transitions plus one sample/second while a goal is active.

        Exceptions are contained here: diagnostic storage must never affect
        the navigation timer or replace its original stop reason.
        """
        try:
            now = time.monotonic() if now is None else now
            active = bool(snapshot.get('active'))
            if not active and not self.was_active:
                return
            guard = guard or {}
            signature = (snapshot.get('state'), snapshot.get('message'), active,
                         guard.get('reason'), guard.get('scan_reason'), guard.get('motion_reason'))
            if signature == self.signature and self.last_at is not None and now-self.last_at < 1:
                return
            event = {'at': time.time(), 'monotonic': now,
                     'navigation': {k: v for k, v in snapshot.items() if k != 'run_id'},
                     'guard': guard, 'scan_stamp': scan_stamp}
            if live is not None:
                points = [(float(x), float(y)) for x, y in live.points
                          if math.isfinite(x) and math.isfinite(y)]
                event['near_points_body'] = sorted(points, key=lambda p: math.hypot(*p))[:64]
                event['scan_healthy'] = live.healthy
                # Retain actual filtered measurements when stopped/error, so
                # an absent return is not later mistaken for free space.
                if snapshot.get('state') != 'moving' and signature != self.signature:
                    event['scan'] = {'ranges': list(live.ranges[:20000]),
                                     'angle_min': live.amin, 'increment': live.inc,
                                     'range_min': live.minimum, 'range_max': live.maximum,
                                     'laser_in_body': live.laser}
            line = json.dumps(json_safe(event), ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n'
            self.directory.mkdir(parents=True, exist_ok=True)
            size = self.path.stat().st_size if self.path.exists() else 0
            if size and size + len(line.encode('utf-8')) > self.max_bytes:
                self.path.replace(self.previous)
            with self.path.open('a', encoding='utf-8') as output:
                output.write(line)
            self.signature = signature
            self.last_at = now
        except Exception:
            self.errors += 1
        finally:
            self.was_active = bool(snapshot.get('active'))
