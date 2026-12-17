"""Two-step gain transition, allowing for the SDK's ~300 ms writes."""

import math


PERIOD = 0.2
# 200 ms initial wait + two ~300 ms writes fits approximately within one second.
STEPS = 2
# Fixed tuning baseline, shared by startup and GUI (both hands, canonical order).
BASE_KP = (20., 20., 8., 25., 4., 5., 20., 4., 1., 5., 20., 4., 1.,
           5., 20., 4., 1., 2., 5., 20., 4., 1.)
BASE_KD = (.5, .5, .2, .25, .1, .2, .25, .1, .01, .2, .25, .1, .01,
           .2, .25, .1, .01, .01, .2, .25, .1, .01)


def gains(values):
    values = list(values)
    if len(values) != 22 or any(
            isinstance(v, bool) or not math.isfinite(v) or v < 0 for v in values):
        raise ValueError('Expected 22 finite, nonnegative gains')
    return values


def scaled_gains(kp_ratio, kd_ratio):
    for name, ratio in (('Kp', kp_ratio), ('Kd', kd_ratio)):
        if isinstance(ratio, bool) or not math.isfinite(ratio) or ratio < 0:
            raise ValueError(f'{name} ratio must be finite and nonnegative')
    return gains(v * kp_ratio for v in BASE_KP), gains(v * kd_ratio for v in BASE_KD)
