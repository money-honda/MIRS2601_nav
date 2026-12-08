"""Per-stage timing for field measurement: one [計測] line every PERIOD seconds (mean and max per stage, and counts)."""
import threading
import time

PERIOD = 5.0
_lock = threading.Lock()
_sums = {}
_hits = {}
_last = [time.monotonic()]


def _flush_if_due(now):
    if now - _last[0] < PERIOD:
        return
    parts = [f'{key} 平均{t / c:.1f}ms 最大{p:.0f}ms' for key, (t, c, p) in _sums.items() if c]
    parts += [f'{key} {n}回' for key, n in _hits.items() if n]
    if parts:
        print('[計測] ' + ' / '.join(parts), flush=True)
    _sums.clear()
    _hits.clear()
    _last[0] = now


def lap(name, since):
    """Record the time since `since` under `name`. Returns now, to start the next stage."""
    now = time.monotonic()
    ms = (now - since) * 1000
    with _lock:
        total, count, peak = _sums.get(name, (0., 0, 0.))
        _sums[name] = (total + ms, count + 1, max(peak, ms))
        _flush_if_due(now)
    return now


def hit(name):
    """Count one occurrence of `name` (shown as N回 in the same [計測] line)."""
    now = time.monotonic()
    with _lock:
        _hits[name] = _hits.get(name, 0) + 1
        _flush_if_due(now)
