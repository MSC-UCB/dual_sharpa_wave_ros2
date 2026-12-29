"""Sharpa Wave adapter. The SDK is imported only by start(), never by mock use.

The injectable sdk_factory returns the same module-shaped API as ``sharpa``.
See docs/hardware.md for source evidence and unverified device behavior.
"""

from collections.abc import Sequence
import functools
import importlib
import math
from pathlib import Path
import threading
import time

from dual_sharpa_wave.driver.backend import BackendError, HandInterface
from dual_sharpa_wave.joints import SDK_TO_URDF_INDEX, URDF_TO_SDK_INDEX
from dual_sharpa_wave.joints import (
    JOINT_COUNT, bounded_joint_positions, joint_names, load_limits, positive, validate_positions,
)
from .friction import FrictionFeedforward
from .gate import CommandGate, SampleTracker
from .interpolator import LinearInterpolator
from .sdk_config import connect_options, sdk_metadata, verify_tactile
from .mit_settings import canonical_gains, gains_match, read_mit_settings, write_verified_gains
from .stream_loop import StreamLoop


def locked(method):
    """The stream thread and ROS callbacks share one SDK connection."""
    @functools.wraps(method)
    def call(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    return call


def load_sdk():
    try:
        return importlib.import_module('sharpa')
    except (ImportError, OSError) as error:
        raise BackendError(
            'Cannot load Sharpa SDK. Configure PYTHONPATH=/opt/sharpa-wave-sdk/python '
            f'and LD_LIBRARY_PATH=/opt/sharpa-wave-sdk/lib for the matching Python ABI. {error}'
        ) from error


class SharpaSdkHand(HandInterface):
    def __init__(self, serial_number: str, speed_coeff: float, current_coeff: float,
                 interpolation: bool, discovery_timeout_sec=10.0, *, sdk_factory=None,
                 clock=time.monotonic, sleep=time.sleep, read_only=False,
                 tactile_enabled=False, side='left', stamp_clock=time.time_ns,
                 control_mode='position', mit_start_tolerance_rad=0.1,
                 command_timeout_sec=0.5, joint_limits=None,
                 joint_limit_tolerance_deg=5.0, recovery_worsening_deg=0.5,
                 recovery_worsening_sec=0.2, mit_kp_ratio=None, mit_kd_ratio=None,
                 max_step_rad=.1, feedback_timeout_sec=.1, tactile_cuda_180=False,
                 mit_feedforward=False, mit_max_torque_ff=.1,
                 input_rate_hz=0.0, stream_rate_hz=500.0, max_target_speed=5.0,
                 max_target_jump_rad=.5):
        if not isinstance(serial_number, str) or not serial_number.strip():
            raise ValueError('sharpa_sdk requires an explicit nonempty serial_number')
        for name, value in (('speed_coeff', speed_coeff), ('current_coeff', current_coeff)):
            if isinstance(value, bool) or not math.isfinite(value) or not 0 < value <= 1:
                raise ValueError(f'{name} must be in (0, 1]')
        if not isinstance(interpolation, bool):
            raise ValueError('interpolation must be bool')
        if not math.isfinite(discovery_timeout_sec) or discovery_timeout_sec <= 0:
            raise ValueError('sdk_discovery_timeout_sec must be finite and positive')
        if control_mode not in ('position', 'mit'):
            raise ValueError('control_mode must be position or mit')
        self.control_mode = control_mode
        self.mit_settings = None
        from dual_sharpa_wave.mit_gains import scaled_gains
        if (mit_kp_ratio is None) != (mit_kd_ratio is None):
            raise ValueError('Provide both startup Kp and Kd ratios')
        self._startup_gains = (None if mit_kp_ratio is None
                               else scaled_gains(mit_kp_ratio, mit_kd_ratio))
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('dual_sharpa_wave'))
        self.names = joint_names(side)
        self.limits = joint_limits if joint_limits is not None else load_limits(share)[side]
        self.speeds = load_limits(share, velocities=True)[side]
        self.gate = CommandGate(positive(max_step_rad, 'max_step_rad'))
        self.feedback_timeout = positive(feedback_timeout_sec, 'feedback_timeout_sec')
        self.device = {}
        self.sample = {}
        self.dynamics = {}
        self.gains_known = True
        self._mit_start_tolerance = mit_start_tolerance_rad
        self._command_timeout = command_timeout_sec
        self.feedforward = mit_feedforward
        self._max_torque_ff = positive(mit_max_torque_ff, 'mit_max_torque_ff')
        if mit_feedforward and control_mode != 'mit':
            raise ValueError('mit_feedforward requires control_mode=mit')
        # Last target submitted with nonzero feedforward. The device holds it until cleared.
        self._feedforward_target = None
        # Zero until set_friction. The stream adds it to any torque from the commands.
        self._friction = FrictionFeedforward(self.names, self._max_torque_ff)
        self.mit_limits = None
        if control_mode == 'mit' and not read_only:
            if interpolation:
                raise ValueError('MIT requires interpolation=false; interpolate targets upstream')
            for name, value in (('mit_start_tolerance_rad', self._mit_start_tolerance),
                                ('command_timeout_sec', self._command_timeout)):
                if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                    raise ValueError(f'MIT requires finite positive {name}')
            from dual_sharpa_wave.driver.mit_limits import MitLimits
            self.mit_limits = MitLimits(self.limits, self.names, joint_limit_tolerance_deg,
                                        recovery_worsening_deg, recovery_worsening_sec)
        self.serial_number = serial_number.strip()
        self.speed_coeff, self.current_coeff = speed_coeff, current_coeff
        self.interpolation = interpolation
        self.discovery_timeout_sec = discovery_timeout_sec
        self._sdk_factory = sdk_factory or load_sdk
        self._clock, self._sleep = clock, sleep
        self._lock = threading.RLock()
        # input_rate_hz=0 writes each command directly. Otherwise a thread sends
        # interpolated targets and the SDK's own interpolation stays off.
        self.streaming = positive(input_rate_hz, 'input_rate_hz', allow_zero=True) > 0
        self._stream_rate = positive(stream_rate_hz, 'stream_rate_hz')
        self._max_jump = positive(max_target_jump_rad, 'max_target_jump_rad')
        top = positive(max_target_speed, 'max_target_speed')
        self._path = LinearInterpolator([min(top, speed) for speed in self.speeds])
        self._loop = None
        self.sent = {}
        self._streaming_now = False
        self._manager = self._hand = None
        self._connection_attempted = False
        self._started = False
        self._faulted = False
        self.read_only = read_only
        self.side = side
        self._tactile_enabled = tactile_enabled
        self._cuda_profile = None
        if tactile_cuda_180:
            if not read_only or not tactile_enabled:
                raise ValueError('tactile_cuda_180 requires read_only and tactile_enabled')
            self._cuda_profile = share / 'config' / 'tactile_cuda_180.json'
        self._stamp_clock = stamp_clock
        self._tactile = None
        if tactile_enabled:
            from dual_sharpa_wave.tactile.cache import channels
            channels(side)  # Validate before any SDK connection is attempted.

    @staticmethod
    def _status(operation, status):
        if getattr(status, 'code', None) != 0:
            raise BackendError(f'{operation} failed: code={getattr(status, "code", None)} '
                               f'{getattr(status, "message", "invalid SDK status")}')

    @staticmethod
    def _bool(operation, result):
        if result is not True:
            raise BackendError(f'{operation} failed: expected True, got {result!r}')

    def start(self):
        if self._faulted:
            raise BackendError('Hardware fault latched; restart the hand node before resuming')
        if self._started:
            return
        try:
            sdk = self._sdk_factory()
            self.device = sdk_metadata(sdk)
            options = connect_options(sdk, self.device, self._tactile_enabled, self._cuda_profile)
            self._manager = sdk.SharpaWaveManager.get_instance()
            deadline = self._clock() + self.discovery_timeout_sec
            while self.serial_number not in self._manager.get_all_device_sn():
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise BackendError(f'Discovery timed out for serial {self.serial_number}')
                self._sleep(min(0.1, remaining))
            self._connection_attempted = True
            self._hand = self._manager.connect(self.serial_number, **options)
            if self._hand is None:
                raise BackendError(f'connect returned no hand for {self.serial_number}')
            info = self._hand.get_device_info()
            expected = sdk.HandSide.LEFT if self.side == 'left' else sdk.HandSide.RIGHT
            if info.hand_side != expected or getattr(info, 'sn', self.serial_number) != self.serial_number:
                raise BackendError(f'{self.serial_number}: device identity or side does not match {self.side}')
            self.device.update(serial=self.serial_number, side=self.side,
                               firmware=getattr(info, 'firmware_version', None),
                               mode=str(getattr(info, 'control_mode', 'unknown')))
            if (not self.read_only and str(self.device.get('sdk_build')).startswith('5.2.0.')
                    and self.device['firmware'] == '3.0.10'):
                raise BackendError('Firmware 3.0.10 requires SDK 5.0.10 for control. Use read_only with 5.2.0')
            if self.read_only and hasattr(info, 'control_mode') and info.control_mode == sdk.ControlMode.MIT:
                try:
                    self.mit_settings = read_mit_settings(self._hand)
                except Exception as error:
                    self.device['gain_error'] = str(error)
            self.tracker = SampleTracker(self.feedback_timeout)
            self.sample = {}
            if self._tactile_enabled:
                from dual_sharpa_wave.tactile.cache import TactileCache
                if not info.has_fingertip_tactile():
                    raise BackendError(f'{self.serial_number}: fingertip tactile is unsupported')
                # A stopped cache stays closed for late callbacks from the old session.
                # Each new session gets fresh pending frames and duplicate tracking.
                self._tactile = TactileCache(self.side, self._stamp_clock, burst=bool(self._cuda_profile))
                self._hand.set_tactile_callback(self._tactile.receive)
            if self.control_mode == 'mit' and not self.read_only:
                self.mit_settings = read_mit_settings(self._hand)
                if self._startup_gains is not None:
                    if self.mit_settings['torque_source'] != 0:
                        raise BackendError('Startup gain ratio requires current-based MIT')
                    if not gains_match(self._startup_gains, canonical_gains(self.mit_settings, URDF_TO_SDK_INDEX)):
                        self._write_gain_parameters(*self._startup_gains)
            settings = () if self.read_only else (
                ('set_control_mode', sdk.ControlMode.MIT if self.control_mode == 'mit'
                 else sdk.ControlMode.POSITION),
                ('set_speed_coeff', self.speed_coeff),
                ('set_current_coeff', self.current_coeff),
                ('set_control_source', sdk.ControlSource.SDK),
            )
            for method, value in settings:
                self._status(method, getattr(self._hand, method)(value))
            if not self.read_only:
                status, actual_mode = self._hand.get_control_mode()
                self._status('get_control_mode', status)
                if actual_mode != settings[0][1]:
                    raise BackendError(f'{self.control_mode.upper()} mode readback mismatch: {actual_mode}')
                self.device['mode'] = str(actual_mode)
            self._bool('start', self._hand.start())
            if self._tactile is not None and not self._hand.is_tactile_ready():
                raise BackendError('Tactile receiver is not ready after start')
            if 'config' in options:
                fps = 180 if self._cuda_profile else 30
                self.device.update(verify_tactile(self._hand, self.side, fps))
            self._started = True
            # Check that real feedback is readable, without issuing a motion command.
            self.get_joint_positions()
            if self.streaming and not self.read_only:
                self._loop = StreamLoop(self._stream_tick, self._stream_rate)
                self._loop.start()
        except Exception as error:
            self._faulted = True
            try:
                self.stop()
            except BackendError as cleanup:
                raise BackendError(f'Hardware startup failed: {error}; cleanup failed: {cleanup}') from error
            raise BackendError(f'Hardware startup failed: {error}') from error

    def _require_started(self, *, command=False):
        if not self._started or self._hand is None:
            raise BackendError('SharpaSdkHand is not started')
        if command and self._faulted:
            raise BackendError('Hardware fault latched; restart the hand node before resuming')

    @locked
    def set_friction(self, positive, negative, travel_rad):
        """Apply at once, also while moving. Keeps the direction found so far."""
        if (any(positive) or any(negative)) and (self.control_mode != 'mit' or not self.streaming):
            raise ValueError('friction feedforward requires MIT and input_rate_hz above 0')
        self._friction.configure(positive, negative, travel_rad)
        if self._path.active:
            # A held target is not rewritten by itself, so refresh the torque on the device.
            self._streaming_now = True
            if self._loop is not None:
                self._loop.wake()

    @property
    def available(self):
        return self._started and not self._faulted

    @property
    def faulted(self):
        return self._faulted

    def _checked_feedforward(self, velocities, torques):
        """Reject the whole command on any excess. Never clip a feedforward silently."""
        if velocities is None and torques is None:
            return None, None
        if not self.feedforward:
            raise ValueError('Velocity and torque feedforward are disabled. Set mit_feedforward')
        result = []
        for label, values, caps in (('velocity', velocities, self.speeds),
                                    ('torque', torques, [self._max_torque_ff] * JOINT_COUNT)):
            values = [0.0] * JOINT_COUNT if values is None else validate_positions(values)
            for name, value, cap in zip(self.names, values, caps):
                if abs(value) > cap:
                    raise ValueError(f'{name}: feedforward {label} {value:.4f} exceeds {cap:.4f}')
            result.append(values)
        return tuple(result)

    def _clear_feedforward(self):
        """Hold the last target without feedforward. Does nothing if none was submitted."""
        target, self._feedforward_target = self._feedforward_target, None
        if target is not None and self._hand is not None:
            self._status('clear feedforward', self._hand.set_mit_control(
                [target[index] for index in SDK_TO_URDF_INDEX],
                [0.0] * JOINT_COUNT, [0.0] * JOINT_COUNT))

    @locked
    def set_joint_positions(self, positions: Sequence[float], *, deadline=None,
                            velocities=None, torques=None) -> list[float]:
        if self.read_only:
            raise BackendError('Read-only session rejects all motion commands')
        self._require_started(command=True)
        if not self.gains_known:
            raise BackendError('Gain readback unknown. Read device gains before motion.')
        canonical = validate_positions(positions)
        velocities, torques = self._checked_feedforward(velocities, torques)
        current = self.get_joint_positions()
        guard = self.mit_limits
        if guard and guard.state != 'normal':
            raise ValueError(f'MIT {guard.state}: {guard.reason}. Use default-pose recovery')
        now = self._clock()
        if self.gate.last_at is not None and now - self.gate.last_at > (self._command_timeout or .5):
            if self._command_timeout > 0:
                self.on_command_timeout()
            self.gate.release()
        target = bounded_joint_positions(canonical, self.limits, self.names)
        if guard and self.gate.previous is None:
            actual = guard.clip(current)
            if max(abs(q - p) for q, p in zip(target, actual)) > self._mit_start_tolerance:
                raise ValueError('MIT takeover target too far from feedback; load current pose first')
            target = actual
            velocities = torques = None  # Takeover holds the measured pose.
        credit = self.gate.check_step(target, current, now, self.speeds, self.names)
        if deadline is not None and time.monotonic() > deadline:
            raise ValueError('Command expired during SDK read')
        if guard:
            self._write_mit(target, velocities, torques)
        else:
            try:
                sdk_positions = [target[i] for i in SDK_TO_URDF_INDEX]
                self._status('set_joint_position', self._hand.set_joint_position(sdk_positions, self.interpolation))
            except Exception as error:
                self._trip(error)
        self.gate.previous = target
        self.gate.credit = credit
        self.gate.last_at = self._clock()
        return target

    @locked
    def submit_target(self, positions, *, due, torques=None, deadline=None):
        """Queue a target that the stream reaches at the monotonic time due."""
        if self.read_only:
            raise BackendError('Read-only session rejects all motion commands')
        if not self.streaming:
            raise BackendError('submit_target requires input_rate_hz')
        self._require_started(command=True)
        if not self.gains_known:
            raise BackendError('Gain readback unknown. Read device gains before motion.')
        _, torques = self._checked_feedforward(None, torques)
        target = bounded_joint_positions(positions, self.limits, self.names)
        current = self.get_joint_positions()
        guard = self.mit_limits
        if guard and guard.state != 'normal':
            raise ValueError(f'MIT {guard.state}: {guard.reason}. Use default-pose recovery')
        now = self._clock()
        if self.gate.last_at is not None and now - self.gate.last_at > (self._command_timeout or .5):
            if self._command_timeout > 0:
                self.on_command_timeout()
            self.gate.release()
        takeover = self.gate.previous is None
        if takeover:
            # Leave from the measured pose, clipped to the model limits.
            origin = [min(hi, max(lo, q)) for q, (lo, hi) in zip(current, self.limits)]
            reach = self._mit_start_tolerance
            message = 'takeover target too far from feedback; load current pose first'
        else:
            origin, reach = self.gate.previous, self._max_jump
            message = 'target jump exceeds max_target_jump_rad'
        for name, a, b in zip(self.names, target, origin):
            if abs(a - b) > reach:
                raise ValueError(f'{name}: {message} ({abs(a - b):.3f} rad)')
        if deadline is not None and time.monotonic() > deadline:
            raise ValueError('Command expired during SDK read')
        zeros = [0.0] * JOINT_COUNT
        if takeover:
            self._path.reset(origin, zeros, now)
            self._friction.reset(origin)
        self._path.add(target, torques or zeros, due, now)
        self.gate.previous = target
        self.gate.last_at = now
        self._streaming_now = True
        if self._loop is not None:
            self._loop.wake()
        return target

    @locked
    def _stream_tick(self):
        """One write. Returns False when there is nothing left to send."""
        if not self.available or not self._path.active or not self._streaming_now:
            return False
        try:
            self.get_joint_positions()
            if self.mit_limits and self.mit_limits.state != 'normal':
                self.halt_stream()
                return False
            position, velocity, torque, done = self._path.step(self._clock())
            if self.control_mode == 'mit':
                cap = self._max_torque_ff
                torque = [min(cap, max(-cap, a + b))
                          for a, b in zip(torque, self._friction.step(position))]
                self._write_mit(position, velocity, torque)
            else:
                velocity = torque = None
                try:
                    self._status('set_joint_position', self._hand.set_joint_position(
                        [position[index] for index in SDK_TO_URDF_INDEX], False))
                except Exception as error:
                    self._trip(error)
        except BackendError:
            return False  # Already latched as a fault. The node reports it.
        self.sent = dict(command=position, command_velocity=velocity, command_torque=torque)
        # The device holds the last target, so stop writing once the path has ended.
        self._streaming_now = not done
        return not done

    @locked
    def halt_stream(self):
        """Stop sending. The device keeps the last target without feedforward."""
        self._path.halt()
        self._streaming_now = False
        self._clear_feedforward()

    def stream_stats(self):
        return self._loop.stats() if self._loop is not None else None

    def _write_mit(self, command, velocities=None, torques=None):
        velocities, torques = velocities or [0.0] * JOINT_COUNT, torques or [0.0] * JOINT_COUNT
        # Set before writing: a failed call may still have reached the device.
        self._feedforward_target = list(command) if any(velocities) or any(torques) else None
        try:
            self._status('set_mit_control', self._hand.set_mit_control(
                *([values[index] for index in SDK_TO_URDF_INDEX]
                  for values in (command, velocities, torques))))
        except Exception as error:
            self._trip(error)

    def require_gain_write(self):
        self._require_started(command=True)
        if self.read_only or self.control_mode != 'mit':
            raise BackendError('Gain adjustment requires writable MIT mode')
        if self.mit_limits.state not in ('normal', 'limit_locked'):
            raise BackendError(f'Gain adjustment unavailable during {self.mit_limits.state}')
        if self.mit_settings['torque_source'] != 0:
            raise BackendError('Gain adjustment currently supports current-based MIT only')

    @locked
    def read_mit_gains(self):
        self._require_started()
        self.gains_known = False
        self.mit_settings = read_mit_settings(self._hand)
        if self.mit_settings['torque_source'] != 0:
            raise BackendError('Gain adjustment currently supports current-based MIT only')
        result = canonical_gains(self.mit_settings, URDF_TO_SDK_INDEX)
        self.gains_known = True
        return result

    @locked
    def write_mit_gains(self, kp, kd):
        from dual_sharpa_wave.mit_gains import gains
        kp, kd = gains(kp), gains(kd)
        self.require_gain_write()
        self.halt_stream()
        self.gains_known = False
        result = self._write_gain_parameters(kp, kd)
        self.gains_known = True
        return result

    def _write_gain_parameters(self, kp, kd):
        result = write_verified_gains(self._hand, kp, kd, SDK_TO_URDF_INDEX, URDF_TO_SDK_INDEX)
        self.mit_settings.update(result)
        return canonical_gains(result, URDF_TO_SDK_INDEX)

    @locked
    def begin_recovery(self):
        self._require_started(command=True)
        if not self.gains_known:
            raise BackendError('Gain verification required')
        if self.mit_limits is None:
            raise BackendError('Recovery requires writable MIT mode')
        self.halt_stream()
        current = self.get_joint_positions()
        self.mit_limits.begin(current)
        self.gate.release()
        return current

    @locked
    def set_recovery_positions(self, positions):
        self._require_started(command=True)
        self.get_joint_positions()
        self._write_mit(self.mit_limits.recovery_target(positions))

    @locked
    def cancel_recovery(self, reason):
        if self.mit_limits is not None and self.mit_limits.state == 'recovering':
            current = self.get_joint_positions()
            self.mit_limits.cancel(current, self._clock())
        self.gate.release()

    @locked
    def finish_recovery(self, tolerance_rad=math.radians(2.0)):
        self._require_started(command=True)
        current = self.get_joint_positions()
        if max(abs(q) for q in current) > tolerance_rad:
            raise BackendError('Measured hand moved away from default pose before completion')
        self.mit_limits.finish(current)
        self.gate.release()

    @locked
    def fail_recovery(self, reason):
        self._trip(BackendError(reason))

    @locked
    def get_joint_positions(self):
        self._require_started()
        try:
            started = time.monotonic_ns()
            state = self._hand.get_states()
            elapsed = time.monotonic_ns() - started
            age = (time.time_ns() // 1000 - state.host_recv_time_us) * 1e-6
            if not -.05 <= age <= self.feedback_timeout:
                raise BackendError(f'SDK joint sample stale or clock invalid ({age:.4f}s)')
            self.tracker.observe(state.sequence, self._clock())
            values = validate_positions(state.angles)
            positions = [values[index] for index in URDF_TO_SDK_INDEX]
            self.sample = dict(sequence=state.sequence, device_us=state.timestamp,
                               host_us=state.host_recv_time_us, read_ns=elapsed,
                               new_samples=self.tracker.samples, duplicates=self.tracker.duplicates,
                               advance=self.tracker.advance)
            # Reported by the SDK, uncalibrated. Never used for control.
            self.dynamics = {}
            for key, field in (('velocity', 'velocities'), ('torque', 'torques')):
                raw = getattr(state, field, None)
                if raw is not None and len(raw) == JOINT_COUNT and all(map(math.isfinite, raw)):
                    self.dynamics[key] = [float(raw[index]) for index in URDF_TO_SDK_INDEX]
            if self.mit_limits is not None:
                self.mit_limits.observe(positions, self._clock())
            return positions
        except Exception as error:
            self._trip(error)

    def _trip(self, error):
        self._faulted = True
        self.fault_reason = str(error)
        if self.mit_limits is not None:
            self.mit_limits.state, self.mit_limits.reason = 'faulted', str(error)
        try:
            self.stop()
        except BackendError as cleanup:
            raise BackendError(f'{error}; cleanup failed: {cleanup}') from error
        raise BackendError(str(error)) from error

    @locked
    def on_command_timeout(self):
        if self.control_mode == 'mit':
            self._require_started()
            # Normal publisher idle: keep feedback/session alive, issue no new target.
            # The device would otherwise keep applying the last feedforward.
            try:
                self.halt_stream()
            except Exception as error:
                self._trip(error)
            # Do not clear hardware faults or change gains/mode/motor enable.
            self.cancel_recovery('Command stream idle; recovery canceled')
            return
        # A stopped SDK session never auto-resumes on the next queued command.
        self._trip(BackendError('Hardware command timeout; SDK stopped and session closed'))

    def take_tactile_frames(self):
        return self._tactile.drain() if self._tactile is not None else ([], None)

    @locked
    def stop(self):
        if self._loop is not None:
            self._loop.close()
            self._loop = None
        self._path.halt()
        self._streaming_now = False
        if self._tactile is not None:
            self._tactile.close()
        hand, manager = self._hand, self._manager
        attempted = self._connection_attempted
        self._manager = None
        self._connection_attempted = self._started = False
        self.gate.release()
        errors = []
        if hand is not None:
            try:
                self._clear_feedforward()
            except Exception as error:
                errors.append(str(error))
            self._hand = None
            try:
                self._bool('stop', hand.stop())
            except Exception as error:
                errors.append(str(error))
        if manager is not None and attempted:
            try:
                # Disconnect only our explicitly configured serial, even on partial startup.
                manager.disconnect(self.serial_number)
            except Exception as error:
                errors.append(str(error))
        if errors:
            raise BackendError('; '.join(errors))
