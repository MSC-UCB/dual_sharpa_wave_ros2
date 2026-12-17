"""ROS-independent limits and paired, sequential joint test trajectories."""

import math
from dataclasses import dataclass

from dual_sharpa_wave.joints import (
    JOINT_COUNT,
    JOINT_SUFFIXES,
    bounded_positions,
    joint_names,
    positive,
    validate_positions,
)


def axis_indices(text):
    axes = tuple(part.strip() for part in text.split(','))
    if not axes or len(set(axes)) != len(axes) or any(a not in JOINT_SUFFIXES for a in axes):
        raise ValueError('axes must be distinct joint suffixes: ' + ','.join(JOINT_SUFFIXES))
    return tuple(JOINT_SUFFIXES.index(a) for a in axes)


@dataclass(frozen=True)
class Waveform:
    kind: str
    amplitude: float = 0.1
    frequency: float = 0.25
    cycles: int = 2
    base_seconds: float = 1.0
    high_seconds: float = 1.0

    def __post_init__(self):
        if self.kind not in ('sine', 'step', 'cosine'):
            raise ValueError('waveform must be cosine, sine or step')
        if not math.isfinite(self.amplitude) or self.amplitude == 0:
            raise ValueError('amplitude/step-size must be finite and nonzero')
        if isinstance(self.cycles, bool) or not isinstance(self.cycles, int) or self.cycles < 1:
            raise ValueError('cycles must be a positive integer')
        positive(self.frequency, 'frequency')
        positive(self.base_seconds, 'base-seconds')
        positive(self.high_seconds, 'high-seconds')
        positive(self.duration, 'trajectory duration')

    @property
    def duration(self):
        if self.kind != 'step':
            return self.cycles / self.frequency
        return self.cycles * (2 * self.base_seconds + self.high_seconds)

    @property
    def excursion(self):
        if self.kind == 'sine':
            return -abs(self.amplitude), abs(self.amplitude)
        return min(0, self.amplitude), max(0, self.amplitude)

    def offset(self, elapsed, ramp=0.0):
        positive(elapsed, 'elapsed', allow_zero=True)
        if elapsed >= self.duration:
            return 0.0
        if self.kind == 'sine':
            a = self.amplitude * math.sin(2 * math.pi * self.frequency * elapsed)
            if ramp > 0:
                a *= blend(min(elapsed, self.duration - elapsed) / ramp)
            return a
        if self.kind == 'cosine':
            return 0.5 * self.amplitude * (1 - math.cos(2 * math.pi * self.frequency * elapsed))
        phase = elapsed % (2 * self.base_seconds + self.high_seconds)
        return (
            self.amplitude if self.base_seconds <= phase < self.base_seconds + self.high_seconds else 0.0
        )


def blend(t):
    t = min(1.0, max(0.0, t))
    return t**3 * (10 + t * (-15 + 6 * t))


class WaveSequence:
    """One same-name axis pair at a time; settle at baseline before advancing."""

    def __init__(
        self,
        baseline,
        limits,
        axes,
        waveform,
        *,
        repeat=1,
        gap=0.25,
        settle_timeout=10.0,
        tolerance=0.02,
        ramp=0.0,
    ):
        self.ramp = positive(ramp, 'ramp', allow_zero=True)
        if not axes or len(set(axes)) != len(axes) or any(i not in range(JOINT_COUNT) for i in axes):
            raise ValueError('invalid or duplicate axes')
        if isinstance(repeat, bool) or not isinstance(repeat, int) or repeat < 1:
            raise ValueError('repeat must be a positive integer')
        self.baseline = {s: bounded_positions(s, baseline[s], limits) for s in baseline}
        self.waveform = waveform
        self.axes = tuple(axes) * repeat
        self.gap = positive(gap, 'gap', allow_zero=True)
        self.settle_timeout = positive(settle_timeout, 'settle-timeout')
        self.tolerance = positive(tolerance, 'tolerance')
        if self.gap >= self.settle_timeout:
            raise ValueError('gap must be less than settle-timeout')
        low, high = waveform.excursion
        for side in self.baseline:
            for axis in axes:
                lo, hi = limits[side][axis]
                q = self.baseline[side][axis]
                if not lo <= q + low <= q + high <= hi:
                    raise ValueError(f'{joint_names(side)[axis]} trajectory exceeds [{lo}, {hi}] rad')
        self.index = 0
        self.started_at = 0.0
        self.settling_at = None
        self.done = False
        self._settled = None

    @property
    def axis_name(self):
        return JOINT_SUFFIXES[self.axes[self.index]]

    def sample(self, elapsed, actual):
        positive(elapsed, 'elapsed', allow_zero=True)
        if self.done:
            return None
        target = {s: q.copy() for s, q in self.baseline.items()}
        if self.settling_at is None:
            local_time = elapsed - self.started_at
            if local_time < self.waveform.duration:
                offset = self.waveform.offset(local_time, self.ramp)
                for side in self.baseline:
                    target[side][self.axes[self.index]] += offset
                return target
            # Always publish the exact baseline at least once before checking arrival.
            self.settling_at = elapsed
            return target
        settled = all(
            abs(q - ref) <= self.tolerance
            for side in self.baseline
            for q, ref in zip(validate_positions(actual[side]), self.baseline[side])
        )
        waiting = elapsed - self.settling_at
        if settled:
            if self._settled is None:
                self._settled = elapsed
        else:
            self._settled = None
        if settled and elapsed - self._settled >= self.gap:
            if self.index == len(self.axes) - 1:
                self.done = True
                return None
            self._settled = None
            self.index += 1
            self.started_at = elapsed
            self.settling_at = None
        elif waiting >= self.settle_timeout:
            raise TimeoutError(f'{self.axis_name}: feedback did not return to baseline')
        return target


ANGLE_RANGES_DEG = (
    (0, 50),
    (0, 10),
    (0, 30),
    (0, 10),
    (0, 40),
    (0, 20),
    (-20, 20),
    (0, 20),
    (0, 20),
    (0, 20),
    (-20, 20),
    (0, 20),
    (0, 20),
    (0, 20),
    (-20, 20),
    (0, 20),
    (0, 20),
    (0, 10),
    (0, 20),
    (-20, 20),
    (0, 20),
    (0, 20),
)
SKIP_MOVE_JOINT_INDEX = (6, 10, 14, 17, 19)


def sample_target(elapsed, scale):
    phase = 2.0 * math.pi * elapsed
    targets = []
    for index, (low, high) in enumerate(ANGLE_RANGES_DEG):
        if index in SKIP_MOVE_JOINT_INDEX:
            targets.append(None)
            continue
        midpoint = (low + high) / 2.0
        half_range = (high - low) / 2.0 * scale
        targets.append(math.radians(midpoint + half_range * math.sin(phase)))
    return targets


class ExampleSequence:
    """Blend in from the live pose and blend out before checking return."""

    def __init__(self, baseline, limits, frequency, cycles, scale, gap, timeout, tolerance):
        self.baseline = {s: bounded_positions(s, q, limits) for s, q in baseline.items()}
        self.frequency, self.scale = frequency, scale
        self.ramp = 2.0
        self.duration = cycles / frequency + 2 * self.ramp
        self.gap, self.timeout, self.tolerance = gap, timeout, tolerance
        self.settled = None
        for phase in (0.25, 0.75):
            target = sample_target(phase, scale)
            for side, q in self.baseline.items():
                bounded_positions(side, [v if v is not None else a for v, a in zip(target, q)], limits)

    def sample(self, elapsed, actual):
        if elapsed >= self.duration:
            if all(
                abs(q - b) <= self.tolerance
                for s, row in self.baseline.items()
                for q, b in zip(validate_positions(actual[s]), row)
            ):
                if self.settled is None:
                    self.settled = elapsed
                elif elapsed - self.settled >= self.gap:
                    return None
            else:
                self.settled = None
            if elapsed - self.duration > self.timeout:
                raise TimeoutError('Example did not return to the starting pose')
            return self.baseline
        a = blend(min(elapsed, self.duration - elapsed) / self.ramp)
        phase = min(self.duration - 2 * self.ramp, max(0.0, elapsed - self.ramp)) * self.frequency
        offsets = sample_target(phase, self.scale)
        return {
            s: [q if v is None else q + a * (v - q) for q, v in zip(row, offsets)]
            for s, row in self.baseline.items()
        }
