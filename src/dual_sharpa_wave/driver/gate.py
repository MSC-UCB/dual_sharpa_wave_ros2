"""Per-session command policy. All times except ROS stamps are monotonic seconds."""

from .backend import BackendError


class SampleTracker:
    """A 16-bit packet counter can wrap. Downsampling skips packets by design."""

    def __init__(self, timeout=.1):
        self.timeout = timeout
        self.sequence = self.changed_at = None
        self.duplicates = self.samples = self.advance = 0

    def observe(self, sequence, now):
        if not 0 <= sequence < 65536:
            raise BackendError('Invalid SDK packet sequence')
        delta = 1 if self.sequence is None else (sequence - self.sequence) % 65536
        if delta >= 32768:
            raise BackendError('SDK sequence regressed or device restarted')
        if delta:
            self.changed_at = now
            self.samples += 1
            if self.sequence is not None:
                self.advance += delta
            self.sequence = sequence
        else:
            self.duplicates += 1
            if now - self.changed_at > self.timeout:
                raise BackendError('SDK joint sample stale')


class CommandGate:
    """Keep validation separate from committing an accepted command."""

    def __init__(self, max_step=.1, max_age=.2):
        self.max_step = max_step
        self.max_age = max_age
        self.accepted = self.rejected = 0
        self.last_stamp = 0
        self.blocked_until = 0
        self.last_error = ''
        self.release()

    def release(self):
        self.owner = self.last_at = self.previous = None
        self.credit = None

    def check_stamp(self, stamp, now, owner):
        if stamp:
            if not -0.05 <= (now - stamp) * 1e-9 <= self.max_age:
                raise ValueError('Command timestamp stale or in the future')
            if stamp <= self.blocked_until:
                raise ValueError('Command predates end of exclusive operation')
            if stamp <= self.last_stamp:
                raise ValueError('Duplicate or out-of-order command')
        if self.owner is not None and self.owner != owner:
            raise ValueError('Another publisher owns control')

    def accept(self, stamp, owner, now):
        self.accepted += 1
        if stamp:
            self.last_stamp = stamp
        self.owner, self.last_at = owner, now

    def check_step(self, command, measured, now, speeds, names):
        # Allow one bounded step of jitter. Credit accrues at the per-joint
        # URDF velocity, never beyond the step cap, even after a long pause.
        start = measured if self.previous is None else self.previous
        elapsed = 0 if self.last_at is None else max(0., now - self.last_at)
        remaining = []
        for i, (target, ref, speed) in enumerate(zip(command, start, speeds)):
            available = self.max_step if self.credit is None else min(
                self.max_step, self.credit[i] + elapsed * speed)
            delta = abs(target - ref)
            if delta > available + 1e-7:
                raise ValueError(f'{names[i]} step {delta:.4f} exceeds {available:.4f} rad')
            remaining.append(max(0., available - delta))
        return remaining
