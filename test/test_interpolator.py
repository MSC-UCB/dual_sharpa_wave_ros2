"""Interpolation and the 500 Hz stream, offline."""

import math
import time

import pytest

from dual_sharpa_wave.driver import sharpa_sdk_hand as module
from dual_sharpa_wave.driver.backend import BackendError
from dual_sharpa_wave.driver.interpolator import LinearInterpolator


def path(speed=5.0):
    p = LinearInterpolator([speed])
    p.reset([0.0], [0.0], 0.0)
    return p


def test_linear_between_targets_then_holds_without_extrapolating():
    p = path()
    p.add([.1], [.04], .1, 0.0)
    p.add([.3], [.04], .2, 0.0)
    q, v, torque, done = p.step(.05)
    assert (q[0], v[0], torque[0], done) == (pytest.approx(.05), pytest.approx(1.0), pytest.approx(.02), False)
    q, v, _, done = p.step(.15)
    assert (q[0], v[0], done) == (pytest.approx(.2), pytest.approx(2.0), False)
    for t in (.2, 5.0):
        q, v, _, done = p.step(t)
        assert (q[0], v[0], done) == (pytest.approx(.3), 0.0, True)


def test_arrival_jitter_does_not_change_a_timestamped_path():
    def run(jitter):
        p, out, k = path(), [], 0
        for i in range(1000):
            now = i * .002
            while k < 50 and now >= k / 30 + jitter[k % len(jitter)]:
                p.add([.2 * math.sin(k / 10)], [0.0], (k + 1) / 30 + .005, now)
                k += 1
            out.append(p.step(now)[0][0])
        return out
    assert run([.001, .004, .002]) == pytest.approx(run([0.0]), abs=1e-9)


def test_speed_limit_holds_for_jumps_late_targets_and_after_a_pause():
    p = path(speed=2.0)
    last, now = 0.0, 0.0
    for add_at, goal, due in ((0.0, .4, .01), (1.0, -.4, 1.01), (3.0, .2, 2.5)):
        while now < add_at:
            now += .002
            p.step(now)
        last = p.position[0]
        p.add([goal], [0.0], due, now)
        for _ in range(600):
            now += .002
            q, v, _, done = p.step(now)
            assert abs(q[0] - last) <= 2.0 * .002 + 1e-9 and abs(v[0]) <= 2.0
            last = q[0]
        assert q[0] == pytest.approx(goal) and done


def make(sdk, real_time=False, **options):
    sdk.degrees = [0.0] * 22
    clock = {} if real_time else dict(clock=sdk.clock, sleep=sdk.sleep)
    hand = module.SharpaSdkHand('LEFT-SERIAL', .3, .6, options.pop('interpolation', False),
                                sdk_factory=lambda: sdk, input_rate_hz=30.0,
                                **clock, **{'control_mode': 'mit', **options})
    hand.start()
    if not real_time:  # Tick by hand on the fake clock.
        hand._loop.close()
        hand._loop = None
    return hand


def writes(sdk, kind='mit_write'):
    return [c for c in sdk.calls if c[0] == kind]


def tick(sdk, hand, count):
    for _ in range(count):
        sdk.now += .002
        if not hand._stream_tick():
            return


def test_mit_stream_starts_at_measured_pose_and_sends_velocity(fake_sdk):
    hand = make(fake_sdk)
    fake_sdk.degrees = [1.0] * 22
    hand.submit_target([.05] * 22, due=.04)
    tick(fake_sdk, hand, 10)
    _, q, v, t = writes(fake_sdk)[-1]
    start = math.radians(1.0)
    assert q == pytest.approx([start + .5 * (.05 - start)] * 22)
    assert v == pytest.approx([(.05 - start) / .04] * 22) and t == [0.0] * 22
    tick(fake_sdk, hand, 50)
    count = len(writes(fake_sdk))
    assert writes(fake_sdk)[-1][1:] == ([.05] * 22, [0.0] * 22, [0.0] * 22)
    tick(fake_sdk, hand, 50)
    assert len(writes(fake_sdk)) == count  # Settled: the device holds the target.
    hand.stop()


def test_position_stream_never_uses_sdk_interpolation(fake_sdk):
    hand = make(fake_sdk, control_mode='position', interpolation=True)
    hand.submit_target([.05] * 22, due=.04)
    tick(fake_sdk, hand, 40)
    sent = writes(fake_sdk, 'write')
    assert len(sent) == 20 and sent[-1][1] == [.05] * 22 and all(c[2] is False for c in sent)
    hand.stop()


def test_rejected_targets_leave_the_running_path_unchanged(fake_sdk):
    hand = make(fake_sdk)
    with pytest.raises(ValueError, match='takeover'):
        hand.submit_target([.15] * 22, due=.04)
    hand.submit_target([.05] * 22, due=.04)
    for bad in ([99.0] * 22, [float('nan')] * 22, [.05 + .51] + [.05] * 21):
        with pytest.raises(ValueError):
            hand.submit_target(bad, due=.08)
    with pytest.raises(ValueError, match='disabled'):
        hand.submit_target([.05] * 22, due=.08, torques=[.01] * 22)
    tick(fake_sdk, hand, 50)
    assert writes(fake_sdk)[-1][1] == [.05] * 22 and hand.available
    hand.stop()


@pytest.mark.parametrize('end', ['on_command_timeout', 'stop', 'begin_recovery'])
def test_ending_the_stream_stops_writes_and_clears_feedforward(fake_sdk, end):
    hand = make(fake_sdk, mit_feedforward=True)
    hand.submit_target([.05] * 22, due=.04, torques=[.05] * 22)
    tick(fake_sdk, hand, 10)
    assert any(writes(fake_sdk)[-1][3])
    getattr(hand, end)()
    count = len(writes(fake_sdk))
    assert writes(fake_sdk)[-1][2:] == ([0.0] * 22, [0.0] * 22)
    tick(fake_sdk, hand, 20)
    assert len(writes(fake_sdk)) == count
    hand.stop()


def test_measured_limit_excursion_halts_the_stream(fake_sdk):
    hand = make(fake_sdk)
    hand.submit_target([.05] * 22, due=.04)
    tick(fake_sdk, hand, 5)
    fake_sdk.degrees = [-20.0] * 22
    fake_sdk.now += .002
    assert hand._stream_tick() is False
    assert hand.mit_limits.state == 'limit_locked' and hand.available
    hand.stop()


def test_thread_streams_jittered_targets_smoothly_and_latches_faults(fake_sdk):
    hand = make(fake_sdk, real_time=True)
    record, original = [], fake_sdk.set_mit_control

    def write(q, v, t):
        record.append((time.monotonic(), q[5]))
        fake_sdk.degrees = [math.degrees(x) for x in q]
        return original(q, v, t)
    fake_sdk.set_mit_control = write
    begin = time.monotonic()
    for k in range(30):
        stamp = begin + k / 30
        time.sleep(max(0.0, stamp + (k % 3) * .001 - time.monotonic()))
        hand.submit_target([0.0] * 5 + [.2 * (1 - math.cos(k / 6))] + [0.0] * 16, due=stamp + 1 / 30 + .005)
    steps = [abs(b[1] - a[1]) for a, b in zip(record, record[1:])]
    largest_input_step = .2 / 6
    assert len(record) > 300 and max(steps) < largest_input_step / 3
    assert hand.stream_stats()['p50_ms'] == pytest.approx(2.0, abs=.3)
    fake_sdk.fail = 'mit_write'
    hand.submit_target([0.0] * 22, due=time.monotonic() + .03)
    time.sleep(.1)
    assert hand.faulted and ('disconnect', 'LEFT-SERIAL') in fake_sdk.calls
    with pytest.raises(BackendError):
        hand.submit_target([0.0] * 22, due=time.monotonic())
