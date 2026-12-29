"""Linear target interpolation without ROS, SDK or threads, so a simulator can use the same code."""

from collections import deque


class LinearInterpolator:
    """Piecewise-linear path through timed targets, limited in speed per joint.

    A target is reached at its due time. Without a later target the path holds: it never
    extrapolates. Extra channels (torque) follow the same timing without a speed limit.
    """

    def __init__(self, speeds):
        self.speeds = tuple(speeds)
        self.knots = deque()
        self.active = False

    def reset(self, position, extra, now):
        """Start at rest from a pose. Drops all earlier targets."""
        self.position, self.extra = list(position), list(extra)
        self.velocity = [0.0] * len(self.position)
        self.start = now, self.position.copy(), self.extra.copy()
        self.time = now
        self.knots.clear()
        self.active = True

    def add(self, position, extra, due, now):
        if not self.active:
            raise RuntimeError('Reset the interpolator before adding targets')
        last = self.knots[-1][0] if self.knots else self.start[0]
        if not self.knots and now > last:
            # The path was holding. Leave the held pose now, not at the old due time.
            # The pause must not count as time to move, or the speed limit would allow a jump.
            self.start = now, self.start[1], self.start[2]
            self.time = last = now
        self.knots.append((max(due, last), list(position), list(extra)))

    def halt(self):
        self.knots.clear()
        self.active = False

    def step(self, now):
        """Advance to now. Returns position, velocity, extra and whether the path has ended."""
        dt = max(0.0, now - self.time)
        self.time = max(self.time, now)
        while self.knots and self.knots[0][0] <= now:
            self.start = self.knots.popleft()
        t0, q0, e0 = self.start
        if self.knots:
            t1, q1, e1 = self.knots[0]
            u = min(1.0, max(0.0, (now - t0) / (t1 - t0)))
            path = [a + u * (b - a) for a, b in zip(q0, q1)]
            slope = [(b - a) / (t1 - t0) for a, b in zip(q0, q1)]
            self.extra = [a + u * (b - a) for a, b in zip(e0, e1)]
        else:
            path, slope, self.extra = q0, [0.0] * len(q0), list(e0)
        done = not self.knots
        for i, (goal, speed) in enumerate(zip(path, self.speeds)):
            delta, allowed = goal - self.position[i], speed * dt
            if abs(delta) > allowed + 1e-12:
                # Behind the path: catch up at the limit, also after the last target.
                delta = allowed if delta > 0 else -allowed
                self.position[i] += delta
                self.velocity[i] = speed if delta > 0 else -speed
                done = False
            else:
                self.position[i] = goal
                self.velocity[i] = min(speed, max(-speed, slope[i]))
        return self.position.copy(), self.velocity.copy(), self.extra.copy(), done
