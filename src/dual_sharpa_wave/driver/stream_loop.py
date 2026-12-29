"""Fixed-rate thread that sends interpolated targets, with timing statistics."""

from collections import deque
import threading
import time


class StreamLoop(threading.Thread):
    """Calls tick() at rate_hz while it returns True, otherwise sleeps until wake()."""

    def __init__(self, tick, rate_hz):
        super().__init__(name='sharpa_stream', daemon=True)
        self.tick, self.period = tick, 1.0 / rate_hz
        self.running = True
        self.event = threading.Event()
        self.intervals = deque(maxlen=int(10 * rate_hz))
        self.late = 0

    def wake(self):
        self.event.set()

    def close(self):
        # No join: a fault inside tick() closes the loop from its own thread.
        self.running = False
        self.event.set()

    def run(self):
        while self.running:
            self.event.wait()
            self.event.clear()
            due, last = time.monotonic(), None
            while self.running and self.tick():
                now = time.monotonic()
                if last is not None:
                    self.intervals.append(now - last)
                last = now
                due += self.period
                if due > now:
                    time.sleep(due - now)
                else:
                    # Skip missed ticks instead of sending a burst.
                    self.late += 1
                    due = now

    def stats(self):
        values = sorted(self.intervals.copy())
        if not values:
            return None
        return dict(samples=len(values), late=self.late,
                    hz=len(values) / sum(values), p50_ms=1e3 * values[len(values) // 2],
                    p99_ms=1e3 * values[int(.99 * (len(values) - 1))], max_ms=1e3 * values[-1])
