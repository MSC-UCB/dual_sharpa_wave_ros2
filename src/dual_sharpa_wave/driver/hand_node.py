"""Shared ROS communication, validation, scheduling and feedback for either backend."""

import math
import json
import signal
import sys
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String

from dual_sharpa_wave.driver.backend import HandInterface
from dual_sharpa_wave.joints import joint_names
from dual_sharpa_wave.joints import canonical_positions, validate_positions
from dual_sharpa_wave.driver.mock_hand import MockHand
from dual_sharpa_wave.qos import hand_qos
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
        )
    raise ValueError("backend must be 'mock' or 'sharpa_sdk'")


class HandNode(Node):
    def __init__(self, **kwargs):
        super().__init__('hand_node', **kwargs)
        self._backend = None
        self._closed = False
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
                'control_mode': 'position',
                'mit_kp_ratio': 0.6, 'mit_kd_ratio': 0.6,
                'mit_start_tolerance_rad': 0.1,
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
            if not 0 < self.settings['tactile_publish_rate_hz'] <= 100:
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
            # Fail before connecting hardware when generated interfaces are missing.
            if self.settings['tactile_enabled']:
                from dual_sharpa_wave.tactile.contract import message_type
                tactile_frame_type = message_type()
            self._backend = create_backend(dict(
                self.settings,
                _tactile_stamp_clock=lambda: self.get_clock().now().to_msg()))
            self._backend.start()
            self.hardware = self.settings['backend'] == 'sharpa_sdk'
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
            self._tactile_publishers = {}
            self._f6_publishers = {}
            self._frame_publishers = {}
            self._tactile_formats = {}
            if self.settings['tactile_enabled']:
                from dual_sharpa_wave.tactile.cache import BLOCKS, FINGERS
                from std_msgs.msg import Float64MultiArray
                from rclpy.qos import QoSProfile, ReliabilityPolicy
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                self._tactile_publishers = {
                    (finger, block): self.create_publisher(
                        Image, f'tactile/{finger}/{block.lower()}', qos)
                    for finger in FINGERS for block in BLOCKS
                }
                self._f6_publishers = {
                    finger: self.create_publisher(Float64MultiArray, f'tactile/{finger}/f6', qos)
                    for finger in FINGERS
                }
                self._frame_publishers = {
                    finger: self.create_publisher(
                        tactile_frame_type, f'tactile/{finger}/frame', qos)
                    for finger in FINGERS
                }
                self._tactile_timer = self.create_timer(
                    1.0 / self.settings['tactile_publish_rate_hz'], self._on_tactile_timer,
                    clock=self._steady_clock)
            self.get_logger().info(
                f"{self.settings['side']} hand ready: backend={self.settings['backend']}, "
                f"rate={self.settings['publish_rate_hz']} Hz, 22 joints in radians, "
                f"control_mode={self.settings['control_mode']}, "
                f"read_only={self.settings['read_only']}, tactile={self.settings['tactile_enabled']}"
            )
        except BaseException:
            self.destroy_node()
            raise

    def _warn(self, category: str, message: str) -> None:
        now = time.monotonic()
        if now - self._warnings.get(category, -math.inf) >= 5.0:
            self.get_logger().warning(message)
            self._warnings[category] = now

    @property
    def _last_command(self):
        return self.gate.last_at

    def release_control(self):
        self.gate.release()
        self.timed_out = False
        self._started_at = time.monotonic()

    def _receive_command(self, msg, info):
        self._on_command(msg, info)

    def _on_command(self, msg: JointState, info=None) -> None:
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        owner = None
        try:
            if self.settings['read_only']:
                raise ValueError('Read-only session')
            if self._recovery and self._recovery.active:
                raise ValueError('Recovery owns control')
            if self._gain_server and self._gain_server.transition.remaining:
                raise ValueError('Adjusting gains')
            if self.settings['control_mode'] == 'mit' and (len(msg.velocity) or len(msg.effort)):
                raise ValueError('MIT position interface requires empty velocity and effort arrays')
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
            actual = self._backend.set_joint_positions(positions)
        except Exception as error:
            self.gate.rejected += 1
            self.gate.last_error = str(error)
            self._warn('command', f'Rejected entire joint command: {error}')
            return
        self.gate.accept(stamp, owner, time.monotonic())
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

    def _on_tactile_timer(self):
        from dual_sharpa_wave.tactile.cache import FINGERS, to_image
        from dual_sharpa_wave.tactile.contract import to_frame_message
        from std_msgs.msg import Float64MultiArray
        frames, error = self._backend.take_tactile_frames()
        if error:
            self._warn('tactile_receive', f'Tactile receive error: {error}')
        for frame in frames:
            finger = FINGERS[frame.channel % 5]
            signature = tuple((key, value.shape, str(value.dtype))
                              for key, value in frame.blocks.items())
            if self._tactile_formats.get(frame.channel) != signature:
                self._tactile_formats[frame.channel] = signature
                self.get_logger().info(
                    f'Tactile ch={frame.channel} {finger} sdk_ts={frame.sdk_ts} '
                    f'frame_id={frame.frame_id} blocks={signature}')
            for block, error in frame.errors.items():
                self._warn(f'tactile_{frame.channel}_{block}', f'{finger}/{block}: {error}')
            for block, array in frame.blocks.items():
                self._tactile_publishers[finger, block].publish(to_image(array, frame.stamp))
            if frame.f6 is not None:
                self._f6_publishers[finger].publish(Float64MultiArray(data=frame.f6.tolist()))
            self._frame_publishers[finger].publish(to_frame_message(
                frame, lambda: self.get_clock().now().to_msg()))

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
