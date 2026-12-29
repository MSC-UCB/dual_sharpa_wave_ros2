"""Shared ROS communication, validation, scheduling and feedback for either backend."""

import math
import json
import signal
import sys
import time
import uuid

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dual_sharpa_wave.driver.backend import HandInterface
from dual_sharpa_wave.joints import JOINT_SUFFIXES, joint_names
from dual_sharpa_wave.joints import canonical_positions, validate_positions
from dual_sharpa_wave.driver.mock_hand import MockHand
from dual_sharpa_wave.qos import hand_qos
from .friction import FrictionFeedforward
from .gate import CommandGate


def create_backend(parameters: dict) -> HandInterface:
    if parameters['backend'] == 'mock':
        return MockHand()
    if parameters['backend'] == 'sharpa_sdk':
        from dual_sharpa_wave.driver.sharpa_sdk_hand import SharpaSdkHand
        return SharpaSdkHand(
            parameters['serial_number'], parameters['speed_coeff'],
            parameters['current_coeff'], parameters['interpolation'],
            parameters['sdk_discovery_timeout_sec'],
            read_only=parameters['read_only'], tactile_enabled=parameters['tactile_enabled'],
            tactile_cuda_180=parameters['tactile_cuda_180'],
            side=parameters['side'], stamp_clock=parameters['_tactile_stamp_clock'],
            control_mode=parameters['control_mode'],
            mit_kp_ratio=parameters['mit_kp_ratio'], mit_kd_ratio=parameters['mit_kd_ratio'],
            mit_start_tolerance_rad=parameters['mit_start_tolerance_rad'],
            command_timeout_sec=parameters['command_timeout_sec'],
            joint_limit_tolerance_deg=parameters['joint_limit_tolerance_deg'],
            recovery_worsening_deg=parameters['recovery_worsening_deg'],
            recovery_worsening_sec=parameters['recovery_worsening_sec'],
            max_step_rad=parameters['max_step_rad'],
            feedback_timeout_sec=parameters['feedback_timeout_sec'],
            mit_feedforward=parameters['mit_feedforward'],
            mit_max_torque_ff=parameters['mit_max_torque_ff'],
            **{key: parameters[key] for key in (
                'input_rate_hz', 'stream_rate_hz', 'max_target_speed', 'max_target_jump_rad')},
        )
    raise ValueError("backend must be 'mock' or 'sharpa_sdk'")


class HandNode(Node):
    def __init__(self, **kwargs):
        super().__init__('hand_node', **kwargs)
        self._backend = None
        self._closed = False
        self._session_id = uuid.uuid4().hex
        self._warnings = {}
        self._gain_server = None
        self._recovery = None
        self._control_state = None
        self.timed_out = False
        try:
            defaults = {
                'side': 'left', 'backend': 'mock', 'publish_rate_hz': 100.0,
                'command_timeout_sec': 0.5, 'serial_number': '',
                'speed_coeff': 0.3, 'current_coeff': 0.6, 'interpolation': True,
                'sdk_discovery_timeout_sec': 10.0,
                'read_only': False, 'tactile_enabled': False, 'tactile_publish_rate_hz': 30.0,
                'control_mode': 'position', 'tactile_cuda_180': False,
                'mit_kp_ratio': 0.6, 'mit_kd_ratio': 0.6,
                'mit_start_tolerance_rad': 0.1,
                'mit_feedforward': False, 'mit_max_torque_ff': 0.1,
                'input_rate_hz': 0.0, 'stream_rate_hz': 500.0, 'stream_allowance_sec': 0.005,
                'max_target_speed': 5.0, 'max_target_jump_rad': 0.5,
                'max_step_rad': 0.1, 'feedback_timeout_sec': 0.1, 'command_max_age_sec': 0.2,
                'joint_limit_tolerance_deg': 5.0,
                'recovery_worsening_deg': 0.5, 'recovery_worsening_sec': 0.2,
                'recovery_client_timeout_sec': 0.5,
            }
            self.settings = {
                name: self.declare_parameter(
                    name, value, ParameterDescriptor(read_only=True),
                ).value
                for name, value in defaults.items()
            }
            self.names = joint_names(self.settings['side'])
            self._friction = self._declare_friction()
            for key in (
                'publish_rate_hz', 'command_timeout_sec',
                'speed_coeff', 'current_coeff', 'tactile_publish_rate_hz',
            ):
                if not math.isfinite(self.settings[key]):
                    raise ValueError(f'{key} must be finite')
            for key in ('publish_rate_hz', 'max_step_rad', 'feedback_timeout_sec', 'command_max_age_sec'):
                if not math.isfinite(self.settings[key]) or self.settings[key] <= 0:
                    raise ValueError(f'{key} must be finite and positive')
            if self.settings['command_timeout_sec'] < 0:
                raise ValueError('command_timeout_sec cannot be negative')
            if self.settings['tactile_cuda_180']:
                if (self.settings['backend'] != 'sharpa_sdk'
                        or self.settings['tactile_publish_rate_hz'] != 180):
                    raise ValueError('tactile_cuda_180 requires sharpa_sdk and tactile_publish_rate_hz=180')
            elif not 0 < self.settings['tactile_publish_rate_hz'] <= 100:
                raise ValueError('tactile_publish_rate_hz must be in (0, 100]')
            if self.settings['control_mode'] not in ('position', 'mit'):
                raise ValueError('control_mode must be position or mit')
            if self.settings['control_mode'] == 'mit' and not self.settings['read_only']:
                if self.settings['interpolation']:
                    raise ValueError('MIT requires interpolation=false')
                for name in ('command_timeout_sec', 'mit_start_tolerance_rad',
                             'joint_limit_tolerance_deg', 'recovery_worsening_deg',
                             'recovery_worsening_sec', 'recovery_client_timeout_sec'):
                    value = self.settings[name]
                    if not math.isfinite(value) or value <= 0:
                        raise ValueError(f'MIT requires finite positive {name}')
            for key in ('input_rate_hz', 'stream_allowance_sec'):
                if not math.isfinite(self.settings[key]) or self.settings[key] < 0:
                    raise ValueError(f'{key} must be finite and nonnegative')
            if self.settings['input_rate_hz'] and self.settings['backend'] != 'sharpa_sdk':
                raise ValueError('input_rate_hz requires sharpa_sdk')
            if self.settings['mit_feedforward'] and (
                    self.settings['control_mode'] != 'mit' or self.settings['backend'] != 'sharpa_sdk'):
                raise ValueError('mit_feedforward requires sharpa_sdk and control_mode=mit')
            self._validate_friction(self._friction)
            # Fail before connecting hardware when generated interfaces are missing.
            if self.settings['tactile_enabled']:
                from dual_sharpa_wave.tactile.contract import message_type
                tactile_frame_type = message_type()
            self._backend = create_backend(dict(
                self.settings,
                _tactile_stamp_clock=lambda: self.get_clock().now().to_msg()))
            if self.settings['tactile_cuda_180']:
                self.get_logger().warning(
                    '180 Hz changes persistent tactile settings. After stopping, restart read-only '
                    'with tactile enabled and tactile_cuda_180:=false to restore 30 Hz.')
            self.hardware = self.settings['backend'] == 'sharpa_sdk'
            self._send_friction()
            self._backend.start()
            self.add_on_set_parameters_callback(self._check_parameters)
            self.add_post_set_parameters_callback(self._apply_parameters)
            self.gate = self._backend.gate if self.hardware else CommandGate()
            self.gate.max_age = self.settings['command_max_age_sec']
            if self.hardware and self.settings['control_mode'] == 'mit' and not self.settings['read_only']:
                self.get_logger().info(
                    f'MIT settings after startup (Kp ratio={self.settings["mit_kp_ratio"]}, '
                    f'Kd ratio={self.settings["mit_kd_ratio"]}): '
                    f'{self._backend.mit_settings}')
            self._started_at = self._last_update = time.monotonic()
            self._publisher = self.create_publisher(JointState, 'joint_states', hand_qos())
            self._subscription = None if self.settings['read_only'] else self.create_subscription(
                JointState, 'joint_command', self._receive_command, hand_qos(),
            )
            if (self.settings['control_mode'] == 'mit' and self.settings['backend'] == 'sharpa_sdk'
                    and not self.settings['read_only']):
                from dual_sharpa_wave.driver.recovery_server import RecoveryServer
                from rclpy.qos import QoSProfile, DurabilityPolicy
                self._state_publisher = self.create_publisher(
                    String, 'control_state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                self._recovery = RecoveryServer(
                    self, self._backend, self.settings['recovery_client_timeout_sec'])
            # Scheduling and timeout use elapsed steady time, not adjustable ROS time.
            self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            if self._recovery is not None:
                from dual_sharpa_wave.driver.mit_gain_server import MitGainServer
                self._gain_server = MitGainServer(self, self._backend, self._steady_clock)
            self._timer = self.create_timer(
                1.0 / self.settings['publish_rate_hz'], self._on_timer,
                clock=self._steady_clock,
            )
            self.tactile = None
            if self.settings['tactile_enabled']:
                from dual_sharpa_wave.tactile.publisher import TactilePublisher
                self.tactile = TactilePublisher(self, self._backend, tactile_frame_type, self._warn)
                self._tactile_timer = self.create_timer(
                    1.0 / self.settings['tactile_publish_rate_hz'], self.tactile.publish,
                    clock=self._steady_clock)
            self._status_pub = self.create_publisher(String, 'driver_status', hand_qos())
            self._events = self.create_publisher(String, 'command_event', 50)
            self._samples = self.create_publisher(String, 'joint_sample', 50)
            self._status_timer = self.create_timer(.1, self.publish_status, clock=self._steady_clock)
            self.get_logger().info(
                f"{self.settings['side']} hand ready: backend={self.settings['backend']}, "
                f"rate={self.settings['publish_rate_hz']} Hz, 22 joints in radians, "
                f"control_mode={self.settings['control_mode']}, "
                f"read_only={self.settings['read_only']}, tactile={self.settings['tactile_enabled']}"
            )
        except BaseException:
            self.destroy_node()
            raise

    def _declare_friction(self):
        """The only parameters that can change while the node runs."""
        def declare(name, value, text):
            return self.declare_parameter(name, value, ParameterDescriptor(description=text)).value
        values = {
            'friction_ff.enabled': declare(
                'friction_ff.enabled', False, 'Add friction feedforward torque in MIT'),
            'friction_ff.reversal_travel_deg': declare(
                'friction_ff.reversal_travel_deg', .5,
                'Degrees the target moves back before the torque has fully reversed'),
        }
        for joint in JOINT_SUFFIXES:
            for sign, motion in (('positive', 'increasing'), ('negative', 'decreasing')):
                name = f'friction_ff.{joint}.{sign}'
                values[name] = declare(name, 0.0, f'Torque magnitude in Nm for {motion} position')
        return values

    @staticmethod
    def _friction_values(values):
        positive, negative = ([values[f'friction_ff.{joint}.{sign}'] for joint in JOINT_SUFFIXES]
                              for sign in ('positive', 'negative'))
        return positive, negative, math.radians(values['friction_ff.reversal_travel_deg'])

    def _validate_friction(self, values):
        """Check stored torques even while disabled, so that enabling them later cannot fail."""
        FrictionFeedforward(self.names, self.settings['mit_max_torque_ff']).configure(
            *self._friction_values(values))
        if values['friction_ff.enabled'] and (
                self.settings['control_mode'] != 'mit' or not self.settings['input_rate_hz']):
            raise ValueError('friction_ff.enabled requires control_mode=mit and input_rate_hz above 0')

    def _send_friction(self):
        if self.hardware:
            positive, negative, travel = self._friction_values(self._friction)
            if not self._friction['friction_ff.enabled']:
                positive = negative = [0.0] * len(self.names)
            self._backend.set_friction(positive, negative, travel)
        self.settings['friction_ff'] = self._friction_summary()

    def _friction_summary(self):
        values = self._friction
        torques = {joint: [values[f'friction_ff.{joint}.{sign}'] for sign in ('positive', 'negative')]
                   for joint in JOINT_SUFFIXES}
        return dict(enabled=values['friction_ff.enabled'],
                    reversal_travel_deg=values['friction_ff.reversal_travel_deg'],
                    torque={joint: pair for joint, pair in torques.items() if any(pair)})

    def _check_parameters(self, parameters):
        changes = {p.name: p.value for p in parameters if p.name in self._friction}
        try:
            if changes:
                self._validate_friction({**self._friction, **changes})
        except ValueError as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _apply_parameters(self, parameters):
        changes = {p.name: p.value for p in parameters if p.name in self._friction}
        if not changes:
            return
        self._friction.update(changes)
        self._send_friction()
        self.get_logger().info(f'Friction feedforward: {self.settings["friction_ff"]}')

    def _warn(self, category: str, message: str) -> None:
        now = time.monotonic()
        if now - self._warnings.get(category, -math.inf) >= 5.0:
            self.get_logger().warning(message)
            self._warnings[category] = now

    @property
    def _last_command(self):
        return self.gate.last_at

    def release_control(self, *, exclusive=False):
        self.gate.release()
        if exclusive:
            self.gate.blocked_until = self.get_clock().now().nanoseconds
        self.timed_out = False
        self._started_at = time.monotonic()

    @property
    def adjusting(self):
        return bool(self._gain_server and self._gain_server.transition.remaining)

    @property
    def recovering(self):
        return bool(self._recovery and self._recovery.active)

    def motion_active(self):
        return self._last_command is not None and time.monotonic() - self._last_command <= (
            self.settings['command_timeout_sec'] or .5)

    def state(self):
        if self.hardware and self._backend.faulted:
            return 'faulted', getattr(self._backend, 'fault_reason', 'SDK fault')
        if self.settings['read_only']:
            return 'read_only', 'Motion disabled'
        if self.adjusting:
            return 'adjusting', 'Gain transition in progress'
        if self.hardware and not self._backend.gains_known:
            return 'unknown_gains', 'Read gains to verify device settings'
        if self.recovering:
            return 'recovering', 'Default-pose action owns control'
        if self.hardware and self._backend.mit_limits:
            guard = self._backend.mit_limits
            if guard.state != 'normal':
                return guard.state, guard.reason
        return ('active' if self.motion_active() else 'ready'), ''

    def publish_status(self):
        state, reason = self.state()
        data = dict(state=state, reason=reason, settings=self.settings, session=self._session_id,
                    stamp_ns=self.get_clock().now().nanoseconds,
                    accepted=self.gate.accepted, rejected=self.gate.rejected,
                    last_stamp=self.gate.last_stamp, last_error=self.gate.last_error)
        if self.hardware:
            data.update(device=self._backend.device, sample=self._backend.sample,
                        gains=self._backend.mit_settings if self._backend.gains_known else None,
                        stream=self._backend.stream_stats())
        self._status_pub.publish(String(data=json.dumps(data)))

    def _event(self, stamp, positions, error='', requested=None):
        if self._events.get_subscription_count():
            data = dict(stamp_ns=stamp, done_ns=time.monotonic_ns(), error=error,
                        position=positions, requested=requested, done_ros_ns=self.get_clock().now().nanoseconds,
                        accepted=self.gate.accepted, rejected=self.gate.rejected)
            self._events.publish(String(data=json.dumps(data)))

    def _receive_command(self, msg, info):
        self._on_command(msg, info)

    def _on_command(self, msg: JointState, info=None) -> None:
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        owner = positions = None
        try:
            if self.settings['read_only']:
                raise ValueError('Read-only session')
            if self._recovery and self._recovery.active:
                raise ValueError('Recovery owns control')
            if self._gain_server and self._gain_server.transition.remaining:
                raise ValueError('Adjusting gains')
            feedforward = {}
            if self.settings['control_mode'] == 'mit' and (len(msg.velocity) or len(msg.effort)):
                if not self.settings['mit_feedforward']:
                    raise ValueError('MIT position interface requires empty velocity and effort arrays')
                for key, values in (('velocities', msg.velocity), ('torques', msg.effort)):
                    if len(values):
                        feedforward[key] = canonical_positions(msg.name, values, self.names)
            positions = canonical_positions(msg.name, msg.position, self.names)
            if self.hardware and info is not None:
                # Jazzy MessageInfo lacks publisher_gid. Only accept unambiguous endpoints.
                endpoints = self.get_publishers_info_by_topic(self._subscription.topic_name)
                if len(endpoints) != 1:
                    raise ValueError('Expected exactly one command publisher')
                owner = bytes(endpoints[0].endpoint_gid).hex()
                if not stamp:
                    stamp = info.get('source_timestamp') or 0
                if not stamp:
                    raise ValueError('Missing command and DDS source timestamps')
            now = time.monotonic()
            if (self._last_command is not None and
                    now - self._last_command > (self.settings['command_timeout_sec'] or .5)):
                if self.hardware and self.settings['command_timeout_sec']:
                    self._backend.on_command_timeout()
                self.release_control()
            self.gate.check_stamp(stamp, self.get_clock().now().nanoseconds, owner)
            deadline = None
            if self.hardware and stamp:
                # Recheck age after the synchronous feedback read.
                age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
                deadline = time.monotonic() + self.gate.max_age - age
            if self.settings['input_rate_hz']:
                if 'velocities' in feedforward:
                    raise ValueError('The driver derives velocity while interpolating. Leave velocity empty')
                # Due one input period after the send time, plus the usual transport delay.
                age = (self.get_clock().now().nanoseconds - stamp) * 1e-9 if stamp else 0.0
                due = (time.monotonic() - age + 1 / self.settings['input_rate_hz']
                       + self.settings['stream_allowance_sec'])
                actual = self._backend.submit_target(
                    positions, due=due, deadline=deadline, **feedforward)
            else:
                actual = self._backend.set_joint_positions(positions, deadline=deadline, **feedforward)
        except Exception as error:
            self.gate.rejected += 1
            self.gate.last_error = str(error)
            self._event(stamp, None, str(error), requested=positions)
            self.publish_status()
            self._warn('command', f'Rejected entire joint command: {error}')
            return
        self.gate.accept(stamp, owner, time.monotonic())
        self._event(stamp, actual, requested=positions)
        self.timed_out = False

    def _on_timer(self) -> None:
        now = time.monotonic()
        dt_sec = max(0.0, now - self._last_update)
        self._last_update = now
        timeout = self.settings['command_timeout_sec']
        reference = self._started_at if self._last_command is None else self._last_command
        was_timed_out = self.timed_out
        self.timed_out = not self.settings['read_only'] and timeout > 0 and now - reference > timeout
        if self.timed_out and not (self._recovery is not None and self._recovery.active):
            if self._last_command is None:
                if not was_timed_out:
                    self.get_logger().info('Waiting for first joint command; no target sent')
            elif self.settings['control_mode'] != 'mit':
                self._warn('timeout', 'Command timeout: no new target sent; applying backend timeout policy')
            if not was_timed_out and self._last_command is not None:
                try:
                    self._backend.on_command_timeout()
                    if self.settings['control_mode'] == 'mit':
                        self.get_logger().info(
                            'MIT command stream idle; next command will reacquire measured pose')
                except Exception as error:
                    self._warn('timeout_backend', f'Backend timeout handling: {error}')
        try:
            self._backend.update(dt_sec)
            positions = validate_positions(self._backend.get_joint_positions())
        except Exception as error:
            if self._recovery is not None:
                self._recovery.fail(str(error))
                self._publish_control_state()
            self._warn('read', f'Backend feedback unavailable; skipping state publication: {error}')
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.names)
        msg.position = positions
        self._publisher.publish(msg)
        if self._samples.get_subscription_count():
            data = dict(stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                        position=positions, sample=self._backend.sample if self.hardware else {},
                        **({**self._backend.dynamics, **self._backend.sent} if self.hardware else {}))
            self._samples.publish(String(data=json.dumps(data)))
        if self._recovery is not None:
            self._recovery.step(positions, time.monotonic())
            self._publish_control_state()

    def _publish_control_state(self):
        guard = self._backend.mit_limits
        state = json.dumps({'state': guard.state, 'reason': guard.reason})
        if state != self._control_state:
            self._state_publisher.publish(String(data=state))
            self.get_logger().info(f'MIT control state: {state}')
            self._control_state = state

    def destroy_node(self):
        if self._closed:
            return
        self._closed = True
        try:
            try:
                if self._recovery is not None:
                    self._recovery.close()
            finally:
                if self._backend is not None:
                    self._backend.stop()
        except Exception as error:
            self.get_logger().error(f'Backend cleanup failed: {error}')
        finally:
            result = super().destroy_node()
        return result


def main(args=None):
    node = None
    rclpy.init(args=args)
    try:
        node = HandNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        print(f'hand_node failed: {error}', file=sys.stderr)
        return 1
    finally:
        # A terminal SIGINT and launch's forwarded SIGINT can arrive separately.
        # Do not allow a second interrupt to skip backend/resource cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if node is not None:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
    return 0
