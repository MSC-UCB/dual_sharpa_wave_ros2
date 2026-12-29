"""One sender loop for smooth waves, steps, acceptance checks and the SDK-style example."""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args

from dual_sharpa_wave.analysis.motion_check import replay
from dual_sharpa_wave.analysis.recording import Recording
from dual_sharpa_wave.analysis.report import plot
from dual_sharpa_wave.joints import JOINT_COUNT, SIDES, load_limits, positive

from .client import CommandClient
from .profiles import (
    SKIP_MOVE_JOINT_INDEX,
    ExampleSequence,
    Waveform,
    WaveSequence,
    axis_indices,
)


def parser_for(kind):
    check = kind == 'check'
    example = kind == 'example'
    parser = argparse.ArgumentParser(description=f'Sharpa {kind}, angles in radians')
    parser.add_argument('--side', choices=(*SIDES, 'both'), default='left' if check else 'both')
    if check:
        parser.add_argument(
            '--execute', action='store_true', help='Send motion. Default prints plan only'
        )
        parser.add_argument('--replay', help='Existing run directory or legacy index_pip.csv')
        parser.add_argument('--profile', choices=['cosine', 'sine', 'step'], default='cosine')
        parser.add_argument('--velocity-ff', action='store_true', help='Send target velocity (MIT)')
        parser.add_argument('--friction-ff', type=float, default=0.0,
                            help='Coulomb torque in Nm along the target velocity (MIT)')
        parser.add_argument('--friction-speed', type=float, default=0.02,
                            help='Speed in rad/s that smooths the friction sign change')
    if not example:
        parser.add_argument(
            '--axes', default='index_PIP' if check else 'thumb_CMC_FE,index_MCP_FE,middle_MCP_FE'
        )
        parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--rate', type=float, default=100.0 if example or check else 30.0)
    parser.add_argument('--cycles', type=int, default=3 if example else (1 if check else 2))
    parser.add_argument('--gap', '--settle-seconds', type=float, default=1.0 if example else 0.25)
    parser.add_argument('--settle-timeout', type=float, default=10.0)
    parser.add_argument('--tolerance', type=float, default=0.02)
    parser.add_argument('--state-timeout', type=float, default=1.0)
    parser.add_argument('--wait-timeout', type=float, default=10.0)
    if example:
        parser.add_argument('--range-scale', type=float, default=1.0)
    else:
        parser.add_argument('--amplitude', '--step-size', type=float, default=0.05 if check else 0.1)
    if kind != 'step':
        parser.add_argument('--frequency', type=float, default=1.0 if example else 0.25)
    if kind in ('step', 'check'):
        parser.add_argument('--base-seconds', type=float, default=1.0)
        parser.add_argument('--high-seconds', type=float, default=1.0)
    return parser


def uses_feedforward(opts):
    return bool(getattr(opts, 'velocity_ff', False) or getattr(opts, 'friction_ff', 0.0))


def feedforward(targets, previous, dt, opts):
    """Per-side velocity and friction torque from two consecutive targets."""
    velocities = {s: [(a - b) / dt if dt > 0 else 0.0 for a, b in zip(q, previous[s])]
                  for s, q in targets.items()}
    torques = {s: [opts.friction_ff * math.tanh(v / opts.friction_speed) for v in row]
               for s, row in velocities.items()}
    if not opts.velocity_ff:
        velocities = {s: [0.0] * JOINT_COUNT for s in targets}
    return velocities, torques


def prepare(kind, opts):
    for name in ('rate', 'state_timeout', 'wait_timeout', 'tolerance', 'settle_timeout'):
        positive(getattr(opts, name), name)
    positive(opts.gap, 'gap', allow_zero=True)
    if opts.gap >= opts.settle_timeout or opts.cycles < 1 or getattr(opts, 'repeat', 1) < 1:
        raise ValueError('Require gap < settle timeout and positive cycles and repetitions')
    profile = getattr(opts, 'profile', kind)
    frequency = getattr(opts, 'frequency', 0.25)
    if profile != 'step' and opts.rate < 10 * positive(frequency, 'frequency'):
        raise ValueError('rate must be at least 10 times frequency')
    if uses_feedforward(opts):
        positive(opts.friction_ff, 'friction-ff', allow_zero=True)
        positive(opts.friction_speed, 'friction-speed')
        if profile == 'step':
            raise ValueError('feedforward requires a smooth profile')
    if kind == 'example':
        positive(opts.range_scale, 'range scale')
        return [i for i in range(JOINT_COUNT) if i not in SKIP_MOVE_JOINT_INDEX], None
    wave = Waveform(
        profile,
        opts.amplitude,
        frequency,
        opts.cycles,
        getattr(opts, 'base_seconds', 1.0),
        getattr(opts, 'high_seconds', 1.0),
    )
    if profile == 'step' and opts.rate * min(wave.base_seconds, wave.high_seconds) < 2:
        raise ValueError('each step segment must span two publication periods')
    return axis_indices(opts.axes), wave


def send_sequence(node, recorder, opts, axes, wave):
    deadline = time.monotonic() + opts.wait_timeout
    while not (all(node.ready(s) for s in node.sides) and recorder.ready()):
        rclpy.spin_once(node, timeout_sec=0.01)
        if time.monotonic() > deadline:
            node.require_ready()
            raise TimeoutError('Missing or duplicated driver event topics')
    if wave is None:
        seq = ExampleSequence(
            node.positions,
            node.limits,
            opts.frequency,
            opts.cycles,
            opts.range_scale,
            opts.gap,
            opts.settle_timeout,
            opts.tolerance,
        )
    else:
        for side in node.sides:
            settings = node.status[side]['settings']
            if (
                wave.kind == 'step'
                and settings['backend'] == 'sharpa_sdk'
                and abs(wave.amplitude) > settings[
                    'max_target_jump_rad' if settings.get('input_rate_hz') else 'max_step_rad']
            ):
                raise ValueError(f'{side}: requested step exceeds the driver step limit')
        seq = WaveSequence(
            node.positions,
            node.limits,
            axes,
            wave,
            repeat=opts.repeat,
            gap=opts.gap,
            settle_timeout=opts.settle_timeout,
            tolerance=opts.tolerance,
            ramp=0.2 / wave.frequency if wave.kind == 'sine' else 0.0,
        )
    if uses_feedforward(opts):
        for side in node.sides:
            settings = node.status[side]['settings']
            if opts.velocity_ff and settings.get('input_rate_hz'):
                raise ValueError(f'{side}: the driver already sends velocity while interpolating')
            if not settings.get('mit_feedforward'):
                raise ValueError(f'{side}: start the driver with mit_feedforward:=true')
            if opts.friction_ff and settings.get('friction_ff', {}).get('enabled'):
                raise ValueError(f'{side}: the driver already adds friction torque')
            if opts.friction_ff > settings['mit_max_torque_ff']:
                raise ValueError(f'{side}: friction-ff exceeds driver mit_max_torque_ff')
    recorder.start()
    start = next_tick = time.monotonic()
    last = previous = None
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=max(0.0, min(0.01, next_tick - time.monotonic())))
        node.require_ready()
        recorder.require_progress()
        now = time.monotonic()
        if now < next_tick:
            continue
        if last is not None and len(recorder.acks) < len(node.sides):
            # Require both sides to acknowledge the initial pose before progressing.
            next_tick = now + 0.001
            start = now
            continue
        if now - next_tick > min(opts.state_timeout, 0.2):
            raise TimeoutError('Command loop stalled')
        elapsed = 0.0 if last is None else now - start
        targets = seq.sample(elapsed, node.positions)
        if targets is None:
            break
        velocities = torques = None
        if uses_feedforward(opts):
            # The first write only takes over the measured pose.
            earlier, at = (targets, elapsed) if previous is None else previous
            velocities, torques = feedforward(targets, earlier, elapsed - at, opts)
            previous = targets, elapsed
        last = node.send(targets, velocities, torques)
        for side, q in targets.items():
            row = dict(stamp_ns=last, position=q)
            if velocities is not None:
                row.update(velocity=velocities[side], effort=torques[side])
            recorder.receive(side, 'target', row)
        next_tick += 1 / opts.rate
        if next_tick <= now:
            next_tick = now + 1 / opts.rate
    if not rclpy.ok():
        raise ExternalShutdownException()
    deadline = time.monotonic() + min(0.5, opts.state_timeout)
    while not all(
        recorder.acks.get(s) == last and recorder.latest.get(s, 0) >= last for s in node.sides
    ):
        if time.monotonic() > deadline or recorder.error:
            raise RuntimeError(recorder.error or 'Final write or feedback missing')
        rclpy.spin_once(node, timeout_sec=0.01)
        node.require_ready()


def main(kind, args=None):
    raw = sys.argv if args is None else [kind, *args]
    parser = parser_for(kind)
    opts = parser.parse_args(remove_ros_args(raw)[1:])
    try:
        if kind == 'check' and opts.replay:
            if opts.execute:
                parser.error('Replay cannot execute motion')
            summary = replay(Path(opts.replay))
            print(json.dumps(summary, indent=2))
            return int(summary['ok'] is False)
        axes, wave = prepare(kind, opts)
        if kind == 'check' and not opts.execute:
            print('Preview only. Check clearance and hardware stop before --execute.', vars(opts))
            return 0
        limits = load_limits(Path(get_package_share_directory('dual_sharpa_wave')))
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    sides = SIDES if opts.side == 'both' else (opts.side,)
    node = recorder = None
    code, reason = 1, 'incomplete'
    rclpy.init(args=raw[1:])
    try:
        node = CommandClient(f'sharpa_{kind}_control', limits, opts.state_timeout, sides=sides)
        recorder = Recording(node, kind, opts, axes)
        send_sequence(node, recorder, opts, axes, wave)
        code, reason = 0, 'sequence completed'
    except (KeyboardInterrupt, ExternalShutdownException):
        code, reason = 130, 'interrupted'
    except Exception as exc:
        reason = str(exc)
        print(f'{kind} failed: {exc}', file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    if recorder:
        summary = recorder.finish(code == 0, reason)
        plot(recorder)
        if not code and not summary['ok']:
            return 1
    return code


def sine_main(args=None):
    return main('sine', args)


def step_main(args=None):
    return main('step', args)
