from __future__ import annotations
import time


class RateLimiter:
    """Simple max_hz limiter. If max_hz<=0 => always allow."""
    def __init__(self, max_hz: float):
        self.max_hz = float(max_hz)
        self._min_dt = 0.0 if self.max_hz <= 0 else 1.0 / self.max_hz
        self._last_t = 0.0

    def allow(self) -> bool:
        if self._min_dt <= 0.0:
            return True
        now = time.monotonic()
        if (now - self._last_t) >= self._min_dt:
            self._last_t = now
            return True
        return False