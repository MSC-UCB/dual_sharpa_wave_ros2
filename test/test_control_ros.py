from pathlib import Path
from unittest.mock import Mock

import pytest
from rclpy.context import Context
import rclpy
from sensor_msgs.msg import JointState

from dual_sharpa_wave.motion import client as control_ros
from dual_sharpa_wave.joints import load_limits
from dual_sharpa_wave.joints import joint_names


@pytest.fixture
def client(request):
    ctx = Context()
    rclpy.init(context=ctx, domain_id=172)
    node = control_ros.CommandClient('test_command_client', load_limits(Path(__file__).parents[1]),
                                     sides=getattr(request, 'param', ('left', 'right')),
                                     context=ctx, enable_rosout=False)
    assert set(node.command_publishers) == set(node.sides)
    assert {sub.topic_name for sub in node.subscriptions_} == {
        f'/sharpa/{side}_hand/joint_states' for side in node.sides}
    node.command_publishers = {s: Mock() for s in node.sides}
    for side in node.command_publishers:
        node.command_publishers[side].get_subscription_count.return_value = 1
        node.on_status(side, Mock(data='{"state":"ready"}'))
        node.on_state(side, JointState(name=list(joint_names(side)), position=[0.02] * 22))
    yield node
    node.destroy_node()
    ctx.try_shutdown()


@pytest.mark.parametrize('client', [('left',), ('right',)], indirect=True)
def test_selected_hand_has_no_other_transport_or_feedback_requirement(client):
    side, = client.sides
    client.require_ready()
    client.send({side: [.02] * 22})
    assert list(client.command_publishers) == [side]
    message = client.command_publishers[side].publish.call_args.args[0]
    assert message.name == list(joint_names(side))


def test_same_stamp_canonical_names_and_atomic_pair_validation(client):
    targets = {'left': [0.02] * 22, 'right': [0.03] * 22}
    client.send(targets)
    left = client.command_publishers['left'].publish.call_args.args[0]
    right = client.command_publishers['right'].publish.call_args.args[0]
    assert left.header.stamp == right.header.stamp
    assert left.name == list(joint_names('left'))
    assert right.name == list(joint_names('right'))
    assert list(left.position) == targets['left']
    targets['right'][0] = 999
    with pytest.raises(ValueError):
        client.send(targets)
    assert client.command_publishers['left'].publish.call_count == 1


def test_stale_invalid_feedback_and_missing_subscriber_stop_commands(client, monkeypatch):
    now = max(client.received_at.values()) + 1.01
    monkeypatch.setattr(control_ros.time, 'monotonic', lambda: now)
    with pytest.raises(RuntimeError, match='stale'):
        client.send({'left': [0.02] * 22})
    client.on_state('left', JointState(name=list(joint_names('left')), position=[0.02] * 22))
    assert not client.ready("left")
    client.on_status("left", Mock(data='{"state":"ready"}'))
    assert client.ready('left')
    client.on_state('left', JointState(position=[0.02] * 22))
    assert not client.ready('left')
    assert 'include joint names' in client.feedback_errors['left']
    client.on_state('left', JointState(name=list(joint_names('left')), position=[0.02] * 22))
    client.command_publishers['left'].get_subscription_count.return_value = 0
    assert not client.ready('left')
    client.command_publishers['left'].publish.assert_not_called()


def test_feedback_reorders_by_name(client):
    client.on_state('left', JointState(name=list(reversed(joint_names('left'))),
                                      position=list(reversed([float(i) for i in range(22)]))))
    assert client.positions['left'] == list(range(22))


def test_no_model_limits_preserves_targets_but_rejects_malformed_pair(client):
    client.limits = None  # Default-pose sender uses this configuration.
    targets = {'left': [0.0] * 22, 'right': [0.0] * 22}
    targets['right'][17] = .26405816452245695
    targets['left'][7] = -.002
    client.send(targets)
    for side in targets:
        assert list(client.command_publishers[side].publish.call_args.args[0].position) == targets[side]
    targets['right'][17] = float('nan')
    with pytest.raises(ValueError):
        client.send(targets)
    for publisher in client.command_publishers.values():
        assert publisher.publish.call_count == 1

@pytest.mark.parametrize('state', ['limit_locked', 'recovering', 'adjusting', 'faulted', 'unknown_gains'])
def test_live_feedback_cannot_override_driver_lock(client, state):
    import json
    client.on_status('left', Mock(data=json.dumps(dict(state=state))))
    assert not client.ready('left')
    with pytest.raises(RuntimeError, match=state):
        client.send({'left': [.02] * 22})


def test_missing_status_or_rejection_stops_pair(client):
    client.send({'left': [.02] * 22})
    client.on_status('left', Mock(data='{"state":"ready","rejected":1,"last_error":"step too large"}'))
    with pytest.raises(RuntimeError, match='step too large'):
        client.send({'left': [.02] * 22, 'right': [.02] * 22})
    client.command_publishers['right'].publish.assert_not_called()
    client.status_at['right'] -= 1
    assert not client.ready('right')


def test_late_status_and_feedback_do_not_regain_control(client):
    client.on_status('left', Mock(data='{"state":"ready","stamp_ns":1}'))
    assert 'stale' in client.unavailable_reason('left')
    client.on_status('left', Mock(data='{"state":"ready"}'))
    msg = JointState(name=list(joint_names('left')), position=[0.] * 22)
    msg.header.stamp.sec = 1
    client.on_state('left', msg)
    assert 'stale' in client.unavailable_reason('left')


def test_quick_driver_restart_requires_fresh_takeover(client):
    client.send({'left': [.02] * 22})
    client.on_status('left', Mock(data='{"state":"ready","session":"new"}'))
    with pytest.raises(RuntimeError, match='restarted'):
        client.send({'left': [.02] * 22})
