"""Per-stage timing for field measurement: one [計測] line every PERIOD seconds (mean and max per stage)."""
import threading
import time

PERIOD = 5.0
_lock = threading.Lock()
_sums = {}
_last = [time.monotonic()]


def lap(name, since):
    """Record the time since `since` under `name`. Returns now, to start the next stage."""
    now = time.monotonic()
    ms = (now - since) * 1000
    with _lock:
        total, count, peak = _sums.get(name, (0., 0, 0.))
        _sums[name] = (total + ms, count + 1, max(peak, ms))
        if now - _last[0] >= PERIOD:
            parts = [f'{key} 平均{t / c:.1f}ms 最大{p:.0f}ms' for key, (t, c, p) in _sums.items() if c]
            if parts:
                print('[計測] ' + ' / '.join(parts), flush=True)
            _sums.clear()
            _last[0] = now
    return now
