"""Friction feedforward from the target alone, without ROS, SDK or threads."""

import math


class FrictionFeedforward:
    """Constant torque per joint along the target's direction of travel.

    Direction comes from accumulated target displacement, not from its velocity: the torque
    turns over gradually and completely once the target has moved back by travel. Smaller
    jitter only changes it in part. A target at rest keeps its torque.
    """

    def __init__(self, names, limit):
        self.names, self.limit = tuple(names), limit
        self.positive = self.negative = [0.0] * len(self.names)
        self.travel = 1.0
        self.reset([0.0] * len(self.names))

    def configure(self, positive, negative, travel):
        """Torque magnitudes in Nm for increasing and decreasing position, travel in rad."""
        positive, negative = [float(x) for x in positive], [float(x) for x in negative]
        if not len(positive) == len(negative) == len(self.names):
            raise ValueError('friction torques need one value per joint and direction')
        for name, *pair in zip(self.names, positive, negative):
            if not all(math.isfinite(x) and 0 <= x <= self.limit for x in pair):
                raise ValueError(f'{name}: friction torques {pair} must be within 0 to {self.limit} Nm')
        if not math.isfinite(travel) or travel <= 0:
            raise ValueError('friction reversal travel must be finite and positive')
        self.positive, self.negative, self.travel = positive, negative, float(travel)

    def reset(self, position):
        self.position = list(position)
        self.direction = [0.0] * len(self.position)  # -1 to 1, unknown at 0

    def step(self, position):
        scale = 2.0 / self.travel
        self.direction = [min(1.0, max(-1.0, d + (q - p) * scale))
                          for d, q, p in zip(self.direction, position, self.position)]
        self.position = list(position)
        return [d * (up if d > 0 else down)
                for d, up, down in zip(self.direction, self.positive, self.negative)]
