"""Inspect a running Sharpa driver. No SDK, publishers or configuration changes."""

import argparse
import json
import time
from collections import defaultdict
from pathlib import Path
from typing import NamedTuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dual_sharpa_wave.joints import SIDES, canonical_positions, joint_names, positive
from dual_sharpa_wave.msg import TactileFrame
from dual_sharpa_wave.tactile.cache import FINGERS

from .recording import run_dir, write_json


class TactileReceipt(NamedTuple):
    arrival: float
    session: str
    sequence: int
    callback_ns: int
    overwritten: int
    duplicates: int
    valid_force: bool


def tactile_metrics(receipts):
    first, last = receipts[0], receipts[-1]
    span = last.arrival - first.arrival
    callback_span = (last.callback_ns - first.callback_ns) * 1e-9
    same_session = all(r.session == first.session for r in receipts)
    return dict(
        received_hz=(len(receipts) - 1) / span if span > 0 else 0.0,
        longest_gap_ms=max((b.arrival - a.arrival for a, b in zip(receipts, receipts[1:])),
                           default=0.0) * 1000,
        callback_hz=((last.sequence - first.sequence) / callback_span
                     if same_session and callback_span > 0 else None),
        overwritten=last.overwritten - first.overwritten if same_session else None,
        duplicates=last.duplicates - first.duplicates if same_session else None,
        invalid_force_frames=sum(not r.valid_force for r in receipts),
    )


def summarize(side, times, states, fingers, publishers, start, now):
    issues = []
    status = states[-1][1] if states else {}
    cfg = status.get('settings', {})
    device = status.get('device', {})
    if not states or now - states[-1][0] > 0.5 or status.get('state') not in ('read_only', 'ready'):
        issues.append('missing, stale or busy driver')
    if cfg.get('backend') != 'sharpa_sdk' or device.get('side') != side or not device.get('serial'):
        issues.append('missing hardware identity or wrong side')
    if cfg.get('serial_number') != device.get('serial'):
        issues.append('serial mismatch')
    if not device.get('firmware') or not device.get('sdk_build'):
        issues.append('SDK build or firmware missing')
    mode = device.get('mode', '').split('.')[-1].lower()
    if mode not in ('mit', 'position') or mode != cfg.get('control_mode'):
        issues.append('device and configured control modes differ or unknown')
    if mode == 'mit' and not status.get('gains'):
        issues.append('MIT gain readback unavailable')
    if publishers:
        issues.append('command publisher present')
    rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
    longest = max((b - a for a, b in zip(times, times[1:])), default=0.0)
    if not times or now - times[-1] > 0.2 or longest > 0.2 or rate < 0.9 * cfg.get('publish_rate_hz', 1):
        issues.append('missing, stale or slow joint feedback')
    first = states[0][1].get('sample', {}) if states else {}
    last = status.get('sample', {})
    new_rate = 0.0
    span = (last.get('host_us', 0) - first.get('host_us', 0)) * 1e-6
    if span > 0:
        new_rate = (last.get('new_samples', 0) - first.get('new_samples', 0)) / span
    samples = last.get('new_samples', 0) - first.get('new_samples', 0)
    duplicates = last.get('duplicates', 0) - first.get('duplicates', 0)
    advance = last.get('advance', 0) - first.get('advance', 0)
    if len({r.get('session') for _, r in states}) > 1:
        issues.append('driver restarted during check')
    if new_rate <= 0:
        issues.append('no fresh SDK packets')
    tactile = {f: tactile_metrics(v) for f, v in fingers.items() if v}
    if cfg.get('tactile_enabled'):
        for finger in FINGERS:
            if not fingers.get(finger) or now - fingers[finger][-1].arrival > 0.5:
                issues.append(f'{finger} tactile missing or stale')
            elif cfg.get('tactile_cuda_180'):
                metrics = tactile[finger]
                if min(metrics['received_hz'], metrics['callback_hz'] or 0) < 0.9 * 180:
                    issues.append(f'{finger} tactile below 90% of 180 Hz or invalid session')
                if metrics['invalid_force_frames']:
                    issues.append(f'{finger} missing or invalid F6 or distributed force')
    import numpy as np

    percentiles = (
        np.percentile(np.diff(times) * 1000, [50, 95, 99, 100]).tolist() if len(times) > 1 else []
    )
    return dict(
        side=side,
        issues=issues,
        status=status,
        publishers=publishers,
        gap_ms=percentiles,
        first_sec=times[0] - start if times else None,
        feedback_hz=rate,
        new_hz=new_rate,
        duplicate_fraction=duplicates / (samples + duplicates) if samples + duplicates > 0 else None,
        packet_advance_hz=advance / span if span > 0 else None,
        longest_gap_ms=longest * 1000,
        tactile=tactile,
        tactile_frames={f: len(v) for f, v in fingers.items()},
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=(*SIDES, 'both'), default='both')
    parser.add_argument('--duration', type=float, default=5.0)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    positive(args.duration, 'duration')
    sides = SIDES if args.side == 'both' else (args.side,)
    data = {s: ([], [], defaultdict(list)) for s in sides}
    errors = []
    rclpy.init()
    node = Node('check_sharpa_hardware', enable_rosout=False, start_parameter_services=False)

    def joint(side, msg):
        try:
            if not msg.name:
                raise ValueError('missing names')
            canonical_positions(msg.name, msg.position, joint_names(side))
            data[side][0].append(time.monotonic())
        except ValueError as exc:
            errors.append(str(exc))

    def tactile(side, finger, msg):
        if (msg.side, msg.finger) != (side, finger):
            errors.append(f'Wrong identity on {side}/{finger}')
            return
        data[side][2][finger].append(TactileReceipt(
            time.monotonic(), msg.session_id, msg.receipt_sequence, msg.receive_monotonic_ns,
            msg.overwritten_frames, msg.duplicate_callbacks,
            msg.f6.status == msg.f6.VALID and msg.dist_force.status == msg.dist_force.VALID))

    try:
        start = time.monotonic()
        for side in sides:
            prefix = f'/sharpa/{side}_hand/'
            node.create_subscription(
                JointState, prefix + 'joint_states', lambda m, s=side: joint(s, m), 10
            )
            node.create_subscription(
                String,
                prefix + 'driver_status',
                lambda m, s=side: data[s][1].append((time.monotonic(), json.loads(m.data))),
                10,
            )
            for f in FINGERS:
                node.create_subscription(
                    TactileFrame,
                    prefix + f'tactile/{f}/frame',
                    lambda m, s=side, finger=f: tactile(s, finger, m),
                    qos_profile_sensor_data,
                )
        while time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        reports = [
            summarize(s, *data[s], node.count_publishers(f'/sharpa/{s}_hand/joint_command'), start, now)
            for s in sides
        ]
        ok = not errors and not any(r['issues'] for r in reports)
        path = args.output or run_dir('check_hardware') / 'summary.json'
        write_json(path, dict(ok=ok, errors=errors, hands=reports))
        for r in reports:
            print(
                f'{r["side"]} ROS {r["feedback_hz"]:.1f} Hz, new {r["new_hz"]:.1f} Hz, '
                f'max gap {r["longest_gap_ms"]:.1f} ms',
                r['issues'] or 'OK',
            )
            if r['tactile']:
                rates = [v['received_hz'] for v in r['tactile'].values()]
                print(f"  Tactile ROS per finger {min(rates):.1f}–{max(rates):.1f} Hz")
        print(path)
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
