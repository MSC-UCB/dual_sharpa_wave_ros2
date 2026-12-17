import pytest

from dual_sharpa_wave.analysis.hardware_check import TactileReceipt, summarize
from dual_sharpa_wave.tactile.cache import FINGERS


@pytest.mark.parametrize(
    'failure', ['none', 'frozen', 'serial', 'mode', 'publisher', 'restart', 'finger', 'gains', 'slow_tactile', 'bad_force']
)
def test_passive_hardware_check(failure):
    status = dict(
        state='read_only',
        session='a',
        settings=dict(
            backend='sharpa_sdk',
            serial_number='test',
            publish_rate_hz=100.0,
            control_mode='mit',
            tactile_enabled=True,
            tactile_cuda_180=True,
        ),
        device=dict(serial='test', side='left', mode='ControlMode.MIT', firmware='3', sdk_build='5'),
        gains={'torque_source': 0},
        sample=dict(host_us=1000, new_samples=1, advance=0, duplicates=0),
    )
    latest = dict(status, sample=dict(host_us=101000, new_samples=10, advance=50, duplicates=1))
    receipts = [TactileReceipt(i / 180, 'hand', i, round(i * 1e9 / 180), 0, 0,
                               failure != 'bad_force') for i in range(19)]
    fingers = {f: receipts for f in FINGERS}
    if failure == 'slow_tactile':
        fingers['thumb'] = receipts[::6]
    if failure == 'frozen':
        latest['sample'] = status['sample']
    if failure == 'serial':
        latest['device']['serial'] = 'wrong'
    if failure == 'mode':
        latest['device']['mode'] = 'ControlMode.POSITION'
    if failure == 'restart':
        latest['session'] = 'b'
    if failure == 'finger':
        fingers.clear()
    if failure == 'gains':
        latest['gains'] = None
    result = summarize(
        'left',
        [i * 0.01 for i in range(11)],
        [(0.0, status), (0.1, latest)],
        fingers,
        int(failure == 'publisher'),
        0.0,
        0.11,
    )
    assert bool(result['issues']) == (failure != 'none')
    if failure == 'none':
        assert result['tactile']['thumb']['received_hz'] == pytest.approx(180.)
        assert result['tactile']['thumb']['callback_hz'] == pytest.approx(180.)
        assert result['duplicate_fraction'] == 0.1
        assert result['new_hz'] == pytest.approx(90.0)
        assert result['packet_advance_hz'] == pytest.approx(500.0)
