"""Offline tactile transport, display and read-only lifecycle tests; no native SDK."""

from array import array as byte_array
from types import SimpleNamespace as NS
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
import rclpy
from builtin_interfaces.msg import Time
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, JointState

from dual_sharpa_wave.driver import hand_node
from dual_sharpa_wave.tactile.publisher import TactilePublisher
from dual_sharpa_wave.driver.backend import BackendError
from dual_sharpa_wave.driver.sharpa_sdk_hand import SharpaSdkHand
from dual_sharpa_wave.tactile.cache import TactileCache, from_image, to_image
from dual_sharpa_wave.tactile.viewer import DisplayData, force_heatmap, parse_args, render


def frame(channel=5, ts=1., value=None):
    return dict(channel=channel, ts=ts, frame_id=int(ts), content={
        'DIST_FORCE': np.ones((6, 7, 3), np.float32) if value is None else value})


def test_cache_owns_data_bounded_latest_and_no_repeat():
    cache = TactileCache('left', lambda: Time(sec=7))
    payload = frame()
    cache.receive(payload)
    payload['content']['DIST_FORCE'][:] = 99
    frames, error = cache.drain()
    assert error is None and len(frames) == 1
    assert frames[0].stamp.sec == 7
    assert np.all(frames[0].blocks['DIST_FORCE'] == 1)
    assert cache.drain() == ([], None)
    cache.receive(payload)
    assert cache.drain() == ([], None)
    for ts in range(2, 100):
        cache.receive(frame(ts=float(ts)))
    assert len(cache.pending) == 1
    assert cache.drain()[0][0].sdk_ts == 99
    cache.close()
    cache.receive(frame(ts=100.))
    assert cache.drain() == ([], None)


@pytest.mark.parametrize('side,channel', [('left', 5), ('right', 0)])
def test_f6_cache_and_publication_without_ros_node(side, channel):
    cache = TactileCache(side, lambda: Time(sec=7))
    payload = frame(channel=channel)
    payload['content']['F6'] = [3., 4., 0., 1., 2., 3.]
    payload['shape'] = {'F6': [1, 1, 6]}
    cache.receive(payload)
    payload['content']['F6'][0] = 99.
    subject = TactilePublisher.__new__(TactilePublisher)
    subject.node = subject
    subject._backend = NS(take_tactile_frames=cache.drain)
    subject._tactile_formats = {}
    subject._tactile_publishers = {('pinky', 'DIST_FORCE'): Mock()}
    subject._f6_publishers = {'pinky': Mock()}
    subject._frame_publishers = {'pinky': Mock()}
    subject.get_clock = Mock()
    subject.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=8)
    subject.get_logger = Mock(return_value=Mock())
    subject._warn = Mock()
    subject.publish()
    subject.publish()
    publisher = subject._f6_publishers['pinky']
    publisher.publish.assert_called_once()
    assert list(publisher.publish.call_args.args[0].data) == [3., 4., 0., 1., 2., 3.]
    payload['ts'] = 2.
    del payload['content']['F6']
    cache.receive(payload)
    subject.publish()
    publisher.publish.assert_called_once()
    for pub in (subject._tactile_publishers['pinky', 'DIST_FORCE'],
                subject._frame_publishers['pinky'], publisher):
        pub.get_subscription_count.return_value = 0
        pub.publish.reset_mock()
    cache.receive(frame(channel=channel, ts=3.))
    subject.publish()
    subject._frame_publishers['pinky'].publish.assert_not_called()
    subject._tactile_publishers['pinky', 'DIST_FORCE'].publish.assert_not_called()


@pytest.mark.parametrize('value,shape', [([1.] * 5, [1, 1, 6]),
                                        ([float('nan')] * 6, [1, 1, 6]),
                                        ([float('inf')] * 6, [1, 1, 6]),
                                        ([1.] * 6, [1, 1, 7])])
def test_invalid_f6_preserves_heatmap(value, shape):
    cache = TactileCache('left')
    payload = frame()
    payload['content']['F6'] = value
    payload['shape'] = {'F6': shape}
    cache.receive(payload)
    result = cache.drain()[0][0]
    assert result.f6 is None and 'F6' in result.errors
    assert 'DIST_FORCE' in result.blocks


def test_cache_wrong_side_and_malformed_blocks_are_not_zero_frames():
    cache = TactileCache('left')
    cache.receive(frame(channel=0))
    frames, error = cache.drain()
    assert not frames and 'channel' in error
    payload = frame(value=np.full((2, 2, 3), np.nan, np.float32))
    payload['content']['RAW'] = np.ones((2, 2), np.uint8)
    cache.receive(payload)
    frames, error = cache.drain()
    assert set(frames[0].blocks) == {'RAW'}
    assert 'nonfinite' in frames[0].errors['DIST_FORCE']
    cache.receive(None)
    assert cache.drain()[1]


@pytest.mark.parametrize('dtype,shape', [(np.uint8, (5, 6)), (np.uint8, (3, 4, 3)),
                                      (np.float32, (4, 5)), (np.float32, (6, 7, 3))])
def test_transport_roundtrip(dtype, shape):
    source = np.arange(np.prod(shape), dtype=dtype).reshape(shape)
    msg = to_image(source, Time(sec=123, nanosec=45))
    assert msg.header.stamp == Time(sec=123, nanosec=45)
    assert np.array_equal(from_image(msg), source)


def test_transport_big_endian_padded_rows_and_bad_stride():
    data = np.arange(12, dtype='>f4').reshape(2, 2, 3)
    wire = b''.join(row.tobytes() + b'PAD!' for row in data)
    msg = Image(height=2, width=2, encoding='32FC3', is_bigendian=1, step=28,
                data=byte_array('B', wire))
    assert np.array_equal(from_image(msg), data)
    msg.step = 20
    with pytest.raises(ValueError):
        from_image(msg)


def test_cache_reshape_from_binding_shape_and_reject_mismatch():
    cache = TactileCache('right')
    payload = frame(channel=4, value=np.arange(18, dtype=np.float32))
    payload['shape'] = {'DIST_FORCE': [2, 3, 3]}
    cache.receive(payload)
    assert cache.drain()[0][0].blocks['DIST_FORCE'].shape == (2, 3, 3)
    payload['ts'] = 2.
    payload['shape']['DIST_FORCE'] = [1, 1, 3]
    cache.receive(payload)
    result = cache.drain()[0][0]
    assert not result.blocks and result.errors


def test_actual_sdk_flat_buffers_and_float_lists():
    cache = TactileCache('left')
    payload = frame(value=[.25] * 10800)
    payload['content']['RAW'] = np.ones(76800, np.uint8)
    payload['shape'] = {'RAW': [1, 240, 320], 'DIST_FORCE': [60, 60, 3]}
    cache.receive(payload)
    result = cache.drain()[0][0]
    assert not result.errors
    assert result.blocks['RAW'].shape == (240, 320)
    assert result.blocks['DIST_FORCE'].shape == (60, 60, 3)
    assert result.blocks['DIST_FORCE'].dtype == np.float32
    payload['content']['DIST_FORCE'][0] = 1e300
    payload['ts'] = 2.
    cache.receive(payload)
    result = cache.drain()[0][0]
    assert 'float32' in result.errors['DIST_FORCE']


def tactile_sdk(fake_sdk, *, side='left', ready=True):
    fake_sdk.HandSide = NS(LEFT='left', RIGHT='right')
    fake_sdk.get_device_info = lambda: NS(hand_side=side, has_fingertip_tactile=lambda: True)
    fake_sdk.is_tactile_ready = lambda: ready
    fake_sdk.set_tactile_callback = lambda callback: setattr(fake_sdk, 'callback', callback)
    return fake_sdk


def test_read_only_sdk_never_configures_or_writes(fake_sdk):
    sdk = tactile_sdk(fake_sdk)
    hand = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: sdk,
                        read_only=True, tactile_enabled=True)
    hand.start()
    assert [call[0] for call in sdk.calls] == ['discover', 'connect', 'start', 'read']
    sdk.callback(frame())
    assert len(hand.take_tactile_frames()[0]) == 1
    with pytest.raises(BackendError, match='Read-only'):
        hand.set_joint_positions([0.] * 22)
    hand.stop()
    sdk.callback(frame(ts=2.))
    assert hand.take_tactile_frames() == ([], None)
    assert sdk.calls[-2:] == [('stop',), ('disconnect', 'LEFT-SERIAL')]
    assert not any(c[0] in ('write', 'mode', 'source', 'speed', 'current') for c in sdk.calls)


@pytest.mark.parametrize('side,channel', [('left', 5), ('right', 0)])
@pytest.mark.parametrize('read_only', [True, False])
def test_tactile_restart_uses_new_session_cache(fake_sdk, side, channel, read_only):
    sdk = tactile_sdk(fake_sdk, side=side)
    hand = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: sdk,
                        read_only=read_only, tactile_enabled=True, side=side,
                        stamp_clock=lambda: Time(sec=5))
    old_callbacks = []
    # Stopping before first start must not prevent future tactile delivery either.
    hand.stop()
    try:
        for _ in range(3):
            hand.start()
            callback = sdk.callback
            assert hand.take_tactile_frames() == ([], None)
            for old_callback in old_callbacks:
                old_callback(frame(channel=channel, ts=99.))
                old_callback(None)
            assert hand.take_tactile_frames() == ([], None)

            # The same frame identity is valid again in a new session.
            callback(frame(channel=channel))
            hand.start()  # Already started: preserve the pending frame and callback.
            assert sdk.callback is callback
            frames, error = hand.take_tactile_frames()
            assert error is None and len(frames) == 1
            assert frames[0].channel == channel
            assert frames[0].stamp == Time(sec=5)

            callback(frame(channel=channel, ts=2.))  # Leave a pending old frame.
            hand.stop()
            hand.stop()
            assert hand.take_tactile_frames() == ([], None)
            old_callbacks.append(callback)
    finally:
        hand.stop()


@pytest.mark.parametrize('side,ready', [('right', True), ('left', False)])
def test_tactile_start_failure_cleans_up(fake_sdk, side, ready):
    sdk = tactile_sdk(fake_sdk, side=side, ready=ready)
    hand = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: sdk,
                        read_only=True, tactile_enabled=True)
    with pytest.raises(BackendError):
        hand.start()
    assert sdk.calls[-2:] == [('stop',), ('disconnect', 'LEFT-SERIAL')]


def test_read_only_ros_node_publishes_new_images_without_motion_subscription(monkeypatch, fake_sdk):
    sdk = tactile_sdk(fake_sdk)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=177)
    adapter = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: sdk,
                           read_only=True, tactile_enabled=True, stamp_clock=lambda: Time(sec=5))
    monkeypatch.setattr(hand_node, 'create_backend', lambda parameters: adapter)
    subject = None
    try:
        subject = hand_node.HandNode(context=ctx, namespace='sharpa/left_hand',
            parameter_overrides=[Parameter('read_only', value=True),
                                 Parameter('tactile_enabled', value=True)])
        assert subject._subscription is None
        assert subject.count_subscribers('/sharpa/left_hand/joint_command') == 0
        subject._on_command(JointState(position=[0.] * 22))
        pub = Mock()
        subject.tactile._tactile_publishers['pinky', 'DIST_FORCE'] = pub
        sdk.callback(frame())
        subject.tactile.publish()
        subject.tactile.publish()
        pub.publish.assert_called_once()
        assert pub.publish.call_args.args[0].header.stamp.sec == 5
        assert not any(c[0] == 'write' for c in sdk.calls)
    finally:
        if subject is not None:
            subject.destroy_node()
        ctx.try_shutdown()


def test_viewer_fixed_scale_stale_and_missing(tmp_path):
    data = DisplayData()
    array = np.ones((60, 60, 3), np.float32)
    key = ('left', 'pinky', 'DIST_FORCE')
    data.receive(key, to_image(array, Time(sec=1)), 1.)
    data.receive(key, to_image(array, Time(sec=1)), 1.1)
    assert data.samples[key].received == 1.  # repeated stamp does not look fresh
    live = render(data, now=1.2, force_max=2.)
    stale = render(data, now=3., force_max=2.)
    assert live.shape == stale.shape == (1050, 1488, 3)
    assert not np.array_equal(live, stale)
    # A value has the same color regardless of other pixels in the frame.
    small = np.array([[[.5, 0., 0.], [1., 0., 0.]]], np.float32)
    large = small.copy()
    large[0, 1] = [100., 0., 0.]
    assert np.array_equal(force_heatmap(small, 1.)[0, 0], force_heatmap(large, 1.)[0, 0])
    assert cv2.imwrite(str(tmp_path / 'viewer.png'), live)
    bad = to_image(array, Time(sec=2))
    bad.data = byte_array('B', b'bad')
    data.receive(key, bad, 4.)
    assert key in data.errors
    render(data, now=4.)


@pytest.mark.parametrize('value', ['0', '-1', 'nan', 'inf'])
def test_invalid_heatmap_scale(value):
    with pytest.raises(SystemExit):
        parse_args(['--force-max', value])


def test_reject_high_rate_with_legacy_sdk_before_discovery(fake_sdk):
    hand = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: fake_sdk,
                         read_only=True, tactile_enabled=True, tactile_cuda_180=True)
    with pytest.raises(BackendError, match='CUDA SDK'):
        hand.start()
    assert not fake_sdk.calls


@pytest.mark.parametrize('fps,failure', [(30, ''), (180, ''), (180, 'fallback'), (30, 'firmware')])
def test_cuda_sdk_tactile_profile_and_readback(fake_sdk, tmp_path, fps, failure):
    import json
    from pathlib import Path
    sdk = tactile_sdk(fake_sdk)
    sdk.__file__ = str(tmp_path / 'python/sharpa/__init__.py')
    (tmp_path / 'VERSION').write_text('BUILD_ID=5.2.0.31\nINFER_ENGINE=cuda\n')
    board = dict(fps=30, infer_from_device=True, update_firmware=failure == 'firmware')
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config/tactile.json').write_text(json.dumps(dict(left=board, right=board)))
    sdk.SharpaWaveConfig = NS
    sdk.connect = Mock(return_value=sdk)
    sdk.tactile_summary = lambda: json.dumps(dict(fingers=[
        dict(channel=c, fps=30 if failure else fps, require_infer=fps == 30) for c in range(5, 10)]))
    hand = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: sdk,
                         read_only=True, tactile_enabled=True, tactile_cuda_180=fps == 180)
    if failure:
        with pytest.raises(BackendError, match='profile'):
            hand.start()
        if failure == 'firmware':
            sdk.connect.assert_not_called()
        else:
            assert sdk.calls[-2:] == [('stop',), ('disconnect', 'LEFT-SERIAL')]
        return
    hand.start()
    try:
        assert hand.device['sdk_build'] == '5.2.0.31'
        assert hand.device['tactile_fps'] == fps
        assert hand.device['infer_from_device'] is (fps == 30)
        config = Path(sdk.connect.call_args.kwargs['config'].tactile_config_file)
        for side in ('left', 'right'):
            opts = json.loads(config.read_text())[side]
            assert opts['fps'] == fps and opts['update_firmware'] is False
            assert opts['infer_from_device'] is (fps == 30)
    finally:
        hand.stop()


def test_incompatible_firmware_blocks_control_before_configuration(fake_sdk, tmp_path):
    fake_sdk.__file__ = str(tmp_path / 'python/sharpa/__init__.py')
    (tmp_path / 'VERSION').write_text('BUILD_ID=5.2.0.31\nINFER_ENGINE=cuda\n')
    fake_sdk.get_device_info = lambda: NS(hand_side='left', firmware_version='3.0.10')
    hand = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: fake_sdk)
    with pytest.raises(BackendError, match='Firmware 3.0.10'):
        hand.start()
    assert [c[0] for c in fake_sdk.calls] == ['discover', 'connect', 'stop', 'disconnect']


def test_cuda_burst_cache_drops_oldest_per_finger_and_drains_once():
    cache = TactileCache('left', burst=True)
    for n in range(1, 7):
        cache.receive(frame(ts=n))
    cache.receive(frame(channel=6))
    frames, error = cache.drain()
    assert not error
    assert [(f.channel, f.receipt_sequence) for f in frames] == [
        (5, 3), (5, 4), (5, 5), (5, 6), (6, 1)]
    assert frames[-2].overwritten == 2
    assert frames[-1].overwritten == 0
    assert cache.drain() == ([], None)


def test_mixed_sdk_paths_fail_before_discovery(fake_sdk, tmp_path, monkeypatch):
    from pathlib import Path
    fake_sdk.__file__ = str(tmp_path / 'python/sharpa/__init__.py')
    (tmp_path / 'VERSION').write_text('BUILD_ID=5.2.0.31\nINFER_ENGINE=cuda\n')
    original = Path.read_text

    def read_text(path):
        if path == Path('/proc/self/maps'):
            return '1000-2000 r-xp 00000000 08:01 123 /other/lib/libsharpa-wave-sdk.so'
        return original(path)

    hand = SharpaSdkHand('LEFT-SERIAL', .3, .6, True, sdk_factory=lambda: fake_sdk, read_only=True)
    monkeypatch.setattr(Path, 'read_text', read_text)
    with pytest.raises(BackendError, match='Mixed Sharpa SDKs'):
        hand.start()
    assert not fake_sdk.calls
