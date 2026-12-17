"""Control protections using only the repository's FakeSdk."""
import time

import pytest

from dual_sharpa_wave.driver.backend import BackendError
from dual_sharpa_wave.driver.gate import CommandGate, SampleTracker
from dual_sharpa_wave.driver.sharpa_sdk_hand import SharpaSdkHand


def adapter(sdk, mode):
    sdk.degrees = [0.] * 22
    return SharpaSdkHand('LEFT-SERIAL', .3, .6, False, sdk_factory=lambda: sdk,
                         clock=sdk.clock, control_mode=mode, mit_kp_ratio=.6, mit_kd_ratio=.6)


@pytest.mark.parametrize('mode', ['mit', 'position'])
def test_swapped_side_without_tactile_fails_before_any_configuration(fake_sdk, mode):
    fake_sdk.side = 'right'
    with pytest.raises(BackendError, match='side'):
        adapter(fake_sdk, mode).start()
    assert {c[0] for c in fake_sdk.calls} <= {'discover', 'connect', 'stop', 'disconnect'}


@pytest.mark.parametrize('mode', ['mit', 'position'])
def test_outside_jump_and_frozen_sample_never_write(fake_sdk, mode):
    hand = adapter(fake_sdk, mode)
    hand.start()
    hand.set_joint_positions([0.] * 22)
    for value in (9., 1., -.01):
        with pytest.raises(ValueError):
            hand.set_joint_positions([0.] * 7 + [value] + [0.] * 14)
    fake_sdk.frozen = True
    fake_sdk.now += .2
    with pytest.raises(BackendError, match='stale'):
        hand.set_joint_positions([0.] * 22)
    assert sum(c[0] in ('write', 'mit_write') for c in fake_sdk.calls) == 1
    assert hand.faulted


def test_stamps_and_owner_only_commit_after_write():
    gate = CommandGate()
    now = time.time_ns()
    gate.check_stamp(now, now, 'a')
    gate.accept(now, 'a', 1.)
    for stamp in (now, now-1, now-10**9, now+10**9):
        with pytest.raises(ValueError):
            gate.check_stamp(stamp, now, 'a')
    with pytest.raises(ValueError):
        gate.check_stamp(now+1, now, 'b')
    assert gate.accepted == 1 and gate.owner == 'a'
    gate.release()
    gate.check_stamp(0, now, 'b')


def test_sequence_wrap_repeat_freeze_and_regression():
    tracker = SampleTracker()
    tracker.observe(65535, 0.)
    tracker.observe(0, .01)
    tracker.observe(0, .02)
    assert tracker.duplicates == 1
    with pytest.raises(BackendError, match='stale'):
        tracker.observe(0, .2)
    with pytest.raises(BackendError, match='regressed'):
        tracker.observe(65534, .21)


def test_position_positive_timeout_cannot_be_bypassed_before_timer(fake_sdk):
    hand = adapter(fake_sdk, 'position')
    hand.start()
    hand.set_joint_positions([.08] * 22)
    fake_sdk.now += .01
    hand.set_joint_positions([.15] * 22)
    fake_sdk.now += 1.
    with pytest.raises(BackendError, match='timeout'):
        hand.set_joint_positions([.15] * 22)
    assert hand.faulted


def test_unknown_gains_require_readback(fake_sdk):
    hand = adapter(fake_sdk, 'mit')
    hand.start()
    fake_sdk.fail = 'gain_write_status'
    with pytest.raises(BackendError):
        hand.write_mit_gains([1.] * 22, [.1] * 22)
    with pytest.raises(BackendError, match='Gain'):
        hand.set_joint_positions([0.] * 22)
    with pytest.raises(BackendError, match='Gain'):
        hand.begin_recovery()
    fake_sdk.fail = None
    hand.read_mit_gains()
    hand.set_joint_positions([0.] * 22)
    hand.stop()


def test_invalid_packet_age_fails_closed(fake_sdk):
    hand = adapter(fake_sdk, 'position')
    hand.start()
    old = fake_sdk.get_states()
    old.host_recv_time_us -= 200_000
    fake_sdk.get_states = lambda: old
    with pytest.raises(BackendError, match='stale'):
        hand.set_joint_positions([0.] * 22)
    assert hand.faulted and not any(c[0]=='write' for c in fake_sdk.calls)


def test_command_expires_during_blocking_feedback_read(fake_sdk, monkeypatch):
    hand = adapter(fake_sdk, 'mit')
    hand.start()
    before = time.monotonic()
    read = fake_sdk.get_states

    def delayed_read():
        monkeypatch.setattr(time, 'monotonic', lambda: before + .3)
        return read()

    fake_sdk.get_states = delayed_read
    with pytest.raises(ValueError, match='expired'):
        hand.set_joint_positions([0.] * 22, deadline=before + .2)
    assert hand.gate.last_at is None
    assert not any(c[0] == 'mit_write' for c in fake_sdk.calls)
    hand.stop()
