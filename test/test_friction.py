"""Driver-side friction feedforward and its runtime parameters, offline."""

import math
import random
from pathlib import Path

import pytest
import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
import yaml

from dual_sharpa_wave.driver import hand_node, sharpa_sdk_hand
from dual_sharpa_wave.driver.friction import FrictionFeedforward
from dual_sharpa_wave.joints import JOINT_SUFFIXES

PIP = JOINT_SUFFIXES.index('index_PIP')
D = math.radians


def one_joint(travel=.5):
    f = FrictionFeedforward(['joint'], .1)
    f.configure([.04], [.08], D(travel))
    return f


def test_torque_turns_over_within_the_reversal_travel_and_stays_at_rest():
    f = one_joint()
    assert f.step([0.0]) == [0.0]  # Direction unknown at the start.
    assert f.step([D(1)]) == [pytest.approx(.04)]
    assert f.step([D(1)]) == [pytest.approx(.04)]
    assert f.step([D(.75)]) == [pytest.approx(0.0, abs=1e-12)]
    assert f.step([D(.625)]) == [pytest.approx(-.04)]
    assert f.step([D(.5)]) == [pytest.approx(-.08)]
    assert f.step([D(-3)]) == [pytest.approx(-.08)]


def test_target_jitter_in_slow_motion_does_not_flip_the_torque():
    rng, f, torques = random.Random(0), one_joint(), []
    for i in range(600):
        torques.append(f.step([D(2.0 * i / 30 + rng.uniform(-.1, .1))])[0])
    assert min(torques[30:]) > .02


@pytest.mark.parametrize('values', [
    ([-.01], [0.0], .01), ([.11], [0.0], .01), ([0.0], [math.nan], .01),
    ([0.0], [0.0], 0.0), ([0.0], [0.0], math.inf), ([0.0, 0.0], [0.0], .01)])
def test_bad_configuration_keeps_the_previous_one(values):
    f = one_joint()
    with pytest.raises(ValueError):
        f.configure(*values)
    assert (f.positive, f.negative) == ([.04], [.08])


@pytest.fixture
def make_node(monkeypatch, fake_sdk):
    fake_sdk.degrees = [0.0] * 22
    monkeypatch.setattr(sharpa_sdk_hand, 'load_sdk', lambda: fake_sdk)
    ctx, nodes = Context(), []
    rclpy.init(context=ctx, domain_id=175)

    def make(**settings):
        settings = {**dict(backend='sharpa_sdk', serial_number='LEFT-SERIAL', control_mode='mit',
                           interpolation=False, input_rate_hz=30.0), **settings}
        node = hand_node.HandNode(context=ctx, enable_rosout=False, parameter_overrides=[
            Parameter(k, value=v) for k, v in settings.items()])
        nodes.append(node)
        if getattr(node._backend, '_loop', None):  # Tick by hand on the fake clock.
            node._backend._loop.close()
            node._backend._loop = None
            node._backend._clock = fake_sdk.clock
        return node
    yield make
    for node in nodes:
        node.destroy_node()
    ctx.try_shutdown()


def last_torque(sdk):
    return [c for c in sdk.calls if c[0] == 'mit_write'][-1][3]


def move(sdk, node, value, ticks=100):
    target = [0.0] * 22
    target[PIP] = value
    node._backend.submit_target(target, due=sdk.now + .03)
    run(sdk, node, ticks)


def run(sdk, node, ticks=100):
    for _ in range(ticks):
        sdk.now += .002
        if not node._backend._stream_tick():
            return


def test_parameters_apply_while_running_and_refresh_a_held_target(make_node, fake_sdk):
    node = make_node(**{'friction_ff.index_PIP.positive': .04, 'friction_ff.index_PIP.negative': .06})
    move(fake_sdk, node, .05)
    assert last_torque(fake_sdk) == [0.0] * 22  # Off by default.

    def change(**values):
        results = node.set_parameters_atomically([
            Parameter('friction_ff.' + k.replace('__', '.'), value=v) for k, v in values.items()])
        run(fake_sdk, node)
        return results
    assert change(enabled=True).successful
    assert last_torque(fake_sdk)[PIP] == pytest.approx(.04)
    assert sum(map(abs, last_torque(fake_sdk))) == pytest.approx(.04)  # Other joints stay at zero.
    move(fake_sdk, node, .03)
    assert last_torque(fake_sdk)[PIP] == pytest.approx(-.06)
    assert change(index_PIP__negative=.08, reversal_travel_deg=1.0).successful
    assert last_torque(fake_sdk)[PIP] == pytest.approx(-.08)
    for bad in (dict(index_PIP__negative=.2), dict(index_PIP__positive=-.01), dict(reversal_travel_deg=0.0),
                dict(index_PIP__negative=.05, index_DIP__positive=9.0)):
        assert not change(**bad).successful
        assert last_torque(fake_sdk)[PIP] == pytest.approx(-.08)
    assert node.settings['friction_ff'] == dict(
        enabled=True, reversal_travel_deg=1.0, torque={'index_PIP': [.04, .08]})
    assert change(enabled=False).successful
    assert last_torque(fake_sdk) == [0.0] * 22


def test_friction_is_cleared_on_idle_and_restarts_from_unknown_direction(make_node, fake_sdk):
    node = make_node(**{'friction_ff.enabled': True, 'friction_ff.index_PIP.positive': .04})
    move(fake_sdk, node, .05)
    node._backend.on_command_timeout()
    assert last_torque(fake_sdk) == [0.0] * 22
    writes = len(fake_sdk.calls)
    assert node.set_parameters([Parameter('friction_ff.index_PIP.positive', value=.05)])[0].successful
    run(fake_sdk, node)
    assert not any(c[0] == 'mit_write' for c in fake_sdk.calls[writes:])  # Idle stays idle.
    fake_sdk.degrees[PIP] = math.degrees(.05)
    fake_sdk.now += 1.0
    move(fake_sdk, node, .05)
    assert last_torque(fake_sdk) == [0.0] * 22


def test_total_torque_stays_within_the_cap(make_node, fake_sdk):
    node = make_node(**{'friction_ff.enabled': True, 'friction_ff.index_PIP.positive': .08,
                        'mit_feedforward': True})
    target = [0.0] * 22
    target[PIP] = .05
    node._backend.submit_target(target, due=fake_sdk.now + .03, torques=[.09] * 22)
    run(fake_sdk, node)
    assert last_torque(fake_sdk)[PIP] == pytest.approx(.1)
    assert last_torque(fake_sdk)[0] == pytest.approx(.09)


@pytest.mark.parametrize('settings', [
    dict(control_mode='position'), dict(input_rate_hz=0.0), dict(backend='mock', input_rate_hz=0.0)])
def test_enabling_needs_the_mit_stream_at_start_and_at_runtime(make_node, settings):
    with pytest.raises(ValueError, match='friction_ff.enabled requires'):
        make_node(**settings, **{'friction_ff.enabled': True})
    node = make_node(**settings)
    result = node.set_parameters([Parameter('friction_ff.enabled', value=True)])[0]
    assert not result.successful and 'requires' in result.reason


def test_startup_only_parameters_stay_read_only(make_node):
    node = make_node()
    assert not node.set_parameters([Parameter('mit_max_torque_ff', value=1.0)])[0].successful


def test_shipped_yaml_uses_known_joints_and_starts_disabled(make_node):
    path = Path(__file__).parents[1] / 'config' / 'dual_sharpa_mit.yaml'
    for entry in yaml.safe_load(path.read_text()).values():
        params = entry['ros__parameters']['friction_ff']
        assert params['enabled'] is False
        flat = {f'friction_ff.{joint}.{sign}': value for joint, pair in params.items()
                if isinstance(pair, dict) for sign, value in pair.items()}
        node = make_node(**flat)
        assert all(node.get_parameter(name).value == value for name, value in flat.items())
