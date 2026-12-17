"""Evaluate recorded motion without ROS or SDK access."""

import csv
import json

import numpy as np

from dual_sharpa_wave.joints import (
    JOINT_COUNT,
    JOINT_SUFFIXES,
    positive,
    selected_sides,
)

DRIFT_RAD = float(np.radians(3.0))


def timing(stamps, rate=None):
    intervals = np.diff(stamps) * 1e-6
    if len(intervals) == 0 or np.any(intervals <= 0):
        return None
    result = dict(
        hz=float(1000 / np.mean(intervals)), gap_ms=np.percentile(intervals, [50, 95, 99, 100]).tolist()
    )
    if rate:
        late = intervals > 1.5 * 1000 / rate
        result['late_fraction'] = float(late.mean())
        result['longest_late_streak'] = int(max(np.diff(np.flatnonzero(~np.r_[False, late, False])) - 1))
    return result


def legacy_metrics(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError('Empty CSV')
    if not {'cmd', 'pos'} <= rows[0].keys():
        raise ValueError('Legacy CSV requires cmd and pos in radians')
    cmd, pos = np.degrees([[float(row[k]) for row in rows] for k in ('cmd', 'pos')])
    if not (np.isfinite(cmd).all() and np.isfinite(pos).all()):
        raise ValueError('Invalid CSV values')
    return dict(
        ok=None,
        reason='Legacy capture lacks write acknowledgements and other axes',
        samples=len(cmd),
        peak_error_deg=float(np.max(abs(pos - cmd))),
        rmse_deg=float(np.mean((pos - cmd) ** 2) ** 0.5),
        end_deg=float(pos[-1] - cmd[0]),
    )


def evaluate(rows, sides, axes, tolerance, completed, *, max_gap=0.2, drift=DRIFT_RAD, rate=None):
    """Screen for gross failures. Record tracking quality separately from motion detection."""
    sides = selected_sides(sides)
    if not axes or any(i not in range(JOINT_COUNT) for i in axes):
        raise ValueError('Expected at least one valid axis')
    positive(tolerance, 'tolerance')
    issues = [] if completed else ['interrupted or incomplete']
    metrics = {}
    for side in sides:
        streams = {
            kind: [r for r in rows if r['side'] == side and r['kind'] == kind]
            for kind in ('target', 'write', 'feedback')
        }
        targets, writes, feedback = streams.values()
        if not targets or not writes or len(feedback) < 2:
            issues.append(f'{side}: missing stream')
            continue
        if any(r.get('error') for r in writes):
            issues.append(f'{side}: command rejected')
            continue
        if [r['stamp_ns'] for r in targets] != [r['stamp_ns'] for r in writes]:
            issues.append(f'{side}: missing or unmatched write')
            continue
        t = np.array([r['stamp_ns'] for r in targets], dtype=np.int64)
        f = np.array([r['stamp_ns'] for r in feedback], dtype=np.int64)
        # Align by original ROS command stamp, never assume one reply per target.
        target = np.asarray([r['position'] for r in targets])
        actual = np.asarray([r['position'] for r in feedback])
        written = np.asarray([r['position'] for r in writes], dtype=float)
        if any(
            q.shape != (n, JOINT_COUNT) or not np.isfinite(q).all()
            for q, n in ((actual, len(f)), (target, len(t)), (written, len(t)))
        ):
            issues.append(f'{side}: invalid values')
            continue
        # Only the first MIT write may replace the request with measured positions.
        if not np.allclose(target[1:], written[1:], rtol=0, atol=1e-7):
            issues.append(f'{side}: written positions differ from target')
        gap = float(np.diff(f).max() * 1e-9)
        if (
            gap > max_gap
            or np.any(np.diff(f) <= 0)
            or np.any(np.diff(t) <= 0)
            or f[0] > t[0] + max_gap * 1e9
            or f[-1] < t[-1]
        ):
            issues.append(f'{side}: feedback gap or invalid timestamps')
        aligned = target[np.maximum(0, np.searchsorted(t, f, side='right') - 1)]
        error = actual - aligned
        report = dict(
            max_gap_ms=gap * 1000, targets=len(t), writes=len(writes), feedback=len(f), axes={}
        )
        done = [r['done_ns'] for r in writes if 'done_ns' in r]
        report['timing'] = dict(target=timing(t, rate), write=timing(done, rate), feedback=timing(f))
        if done and (
            len(done) != len(t) or not report['timing']['write'] or max(np.diff(done)) > max_gap * 1e9
        ):
            issues.append(f'{side}: write gap or invalid timestamps')
        report['first_write_delta_rad'] = float(np.max(abs(target[0] - written[0])))
        metrics[side] = report
        baseline = target[0]
        for axis in axes:
            name = JOINT_SUFFIXES[axis]
            q = actual[:, axis] - baseline[axis]
            reference = target[:, axis] - baseline[axis]
            excursion = float(np.max(abs(reference)))
            directions = [sign for sign in (1, -1) if max(sign * reference) > 1e-6]
            if not directions:
                issues.append(f'{side}/{name}: no requested movement')
            for sign in directions:
                peak = max(sign * reference)
                moving = sign * (aligned[:, axis] - baseline[axis]) > 0.1 * peak
                edges = np.diff(np.r_[False, moving, False].astype(int))
                windows = zip(np.where(edges == 1)[0], np.where(edges == -1)[0])
                if (
                    not moving.any()
                    or np.ptp(q) < 0.2 * peak
                    or any(max(sign * q[a:b]) < 0.2 * peak for a, b in windows)
                ):
                    issues.append(f'{side}/{name}: missing directional response')
            report['axes'][name] = dict(
                request_rad=excursion,
                min_rad=float(q.min()),
                max_rad=float(q.max()),
                max_error_rad=float(abs(error[:, axis]).max()),
                rmse_rad=float(np.mean(error[:, axis] ** 2) ** 0.5),
                final_error_rad=float(q[-1]),
            )
        idle = [i for i in range(JOINT_COUNT) if i not in axes]
        other = float(np.max(abs(actual[:, idle] - baseline[idle]))) if idle else 0.0
        report['other_drift_rad'] = other
        if other > drift:
            issues.append(f'{side}: other joint drift')
        outside = np.flatnonzero(np.max(abs(actual - baseline), axis=1) > tolerance)
        settled_from = outside[-1] + 1 if outside.size else 0
        report['final_hold_sec'] = float((f[-1] - f[min(settled_from, len(f) - 1)]) * 1e-9)
        if np.max(abs(actual[-1] - baseline)) > tolerance:
            issues.append(f'{side}: not settled')
    return dict(ok=not issues, issues=issues, hands=metrics)


def replay(path):
    if path.suffix == '.csv':
        return legacy_metrics(path)
    info = json.loads((path / 'run.json').read_text())
    with (path / 'events.jsonl').open() as stream:
        rows = [json.loads(line) for line in stream]
    result = evaluate(
        rows,
        info['sides'],
        info['axes'],
        info['tolerance'],
        info.get('completed', False),
        rate=info.get('options', {}).get('rate'),
    )
    result['reason'] = info.get('reason')
    return result
