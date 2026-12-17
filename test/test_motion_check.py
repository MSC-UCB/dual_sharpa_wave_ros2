import math
from pathlib import Path

import pytest

from dual_sharpa_wave.analysis.motion_check import evaluate, legacy_metrics
from dual_sharpa_wave.joints import load_limits
from dual_sharpa_wave.motion.profiles import ExampleSequence, Waveform, WaveSequence


def test_single_side_cosine_and_sample_begin_on_feedback():
    limits = load_limits(Path(__file__).parents[1])
    zero = {'left': [0.0] * 22}
    wave = Waveform('cosine', 0.05, 0.5, 1)
    seq = WaveSequence(zero, limits, (7,), wave)
    assert seq.sample(0, zero) == zero
    assert seq.sample(1.0, zero)['left'][7] == pytest.approx(0.05)
    assert seq.sample(2.0, zero) == zero
    example = ExampleSequence(zero, limits, 1.0, 2, 0.5, 1.0, 10.0, 0.02)
    assert example.sample(0, zero) == zero
    assert example.sample(example.duration, zero) == zero


@pytest.mark.parametrize(
    'failure',
    [
        'stuck',
        'offset_stuck',
        'missing',
        'rejected',
        'interrupted',
        'drift',
        'wrong_direction',
        'wrong_write',
        'none',
    ],
)
def test_missing_motion_never_passes(failure):
    rows = []
    for i, v in enumerate([0.0, 0.05, 0.05, 0.0, 0.0]):
        q = [0.0] * 22
        q[7] = v
        for kind in ('target', 'write', 'feedback'):
            if kind == 'write' and failure == 'missing':
                continue
            measured = q.copy()
            if kind == 'write' and failure == 'wrong_write':
                measured[7] = 0.0
            if kind == 'feedback':
                if failure == 'stuck':
                    measured[7] = 0.0
                if failure == 'offset_stuck':
                    measured[7] = 0.015
                if failure == 'drift':
                    measured[3] = 0.3
                if failure == 'wrong_direction':
                    measured[7] = -v
            rows.append(
                dict(
                    kind=kind,
                    side='left',
                    stamp_ns=10**7 * i,
                    position=measured,
                    error='denied' if failure == 'rejected' and kind == 'write' else '',
                )
            )
    assert evaluate(rows, ['left'], [7], 0.02, failure != 'interrupted')['ok'] == (failure == 'none')
    assert not evaluate(rows, ['left', 'right'], [7], 0.02, True)['ok']


def test_replay_old_csv_does_not_assert_hardware_success(tmp_path):
    path = tmp_path / 'old.csv'
    path.write_text('t,cmd,pos,fb_age\n0,0,0,.01\n.1,.1,0,.01\n')
    report = legacy_metrics(path)
    assert report['peak_error_deg'] == pytest.approx(math.degrees(0.1))
    assert report['ok'] is None


def test_missing_write_or_feedback_aborts_while_running(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock

    from dual_sharpa_wave.analysis.recording import Recording

    monkeypatch.setenv('SHARPA_RUN_DIR', str(tmp_path))
    q = [0.0] * 22
    node = Mock(sides=['left'], status={}, positions={'left': q})
    rec = Recording(node, 'lost', SimpleNamespace(tolerance=0.02), [7])
    rec.start()
    rec.receive('left', 'target', dict(stamp_ns=42, position=q))
    rec.pending['left'][0]['received_ns'] -= 300_000_000
    with pytest.raises(TimeoutError, match='missing write'):
        rec.require_progress()
    rec.receive('left', 'write', dict(stamp_ns=43, position=q))
    with pytest.raises(RuntimeError, match='out-of-order'):
        rec.require_progress()
    assert not rec.finish(False, 'lost')['ok']


def test_write_periods_count_late_streaks():
    from dual_sharpa_wave.analysis.motion_check import timing

    stats = timing([0, 10_000_000, 30_000_000, 50_000_000, 60_000_000], 100)
    assert stats['late_fraction'] == 0.5
    assert stats['longest_late_streak'] == 2


@pytest.mark.parametrize('cwd', ['workspace', 'repository'])
def test_default_recording_directory_is_repository_runs(tmp_path, monkeypatch, cwd):
    from dual_sharpa_wave.analysis.recording import run_dir

    repo = tmp_path / 'src/dual_sharpa_wave_ros2'
    marker = repo / 'src/dual_sharpa_wave/joints.py'
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.delenv('SHARPA_RUN_DIR', raising=False)
    monkeypatch.chdir(tmp_path if cwd == 'workspace' else repo)
    output = run_dir('check')
    assert output.is_dir() and output.parent == repo / 'runs'
