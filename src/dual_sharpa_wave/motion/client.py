"""Shared ROS command transport for GUI and waveform tools; no backend imports."""

import time
import json
from std_msgs.msg import String

from rclpy.node import Node
from sensor_msgs.msg import JointState

from dual_sharpa_wave.joints import SIDES, bounded_positions, positive, selected_sides
from dual_sharpa_wave.joints import joint_names
from dual_sharpa_wave.joints import canonical_positions, validate_positions
from dual_sharpa_wave.qos import hand_qos


class CommandClient(Node):
    def __init__(self, name, limits, state_timeout=1.0, *, sides=SIDES, **kwargs):
        """With limits=None, validate message shape/finite values without clipping."""
        self.sides = selected_sides(sides)
        super().__init__(name, **kwargs)
        self.limits = limits
        self.state_timeout = positive(state_timeout, 'state-timeout')
        self.status = {}
        self.status_at = {}
        self.refused = {}
        self.sent_stamp = {}
        self.positions = {}
        self.received_at = {}
        self.feedback_errors = {}
        self.command_publishers = {}
        self.subscriptions_ = []
        for side in self.sides:
            self.command_publishers[side] = self.create_publisher(
                JointState, f'/sharpa/{side}_hand/joint_command', hand_qos())
            self.create_subscription(
                String, f'/sharpa/{side}_hand/driver_status',
                lambda msg, side=side: self.on_status(side, msg), hand_qos())
            self.subscriptions_.append(self.create_subscription(
                JointState, f'/sharpa/{side}_hand/joint_states',
                lambda msg, side=side: self.on_state(side, msg), hand_qos()))

    def on_status(self, side, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or not isinstance(data.get('state'), str):
                raise ValueError('invalid driver_status')
            prev = self.status.get(side, {})
            if side in self.sent_stamp and data.get('session') != prev.get('session'):
                self.refused[side] = 'Driver restarted. Reload current pose.'
            elif side in self.sent_stamp and data.get('rejected', 0) != prev.get('rejected', 0):
                self.refused[side] = data.get('last_error') or 'driver rejected command'
            self.status[side] = data
            self.status_at[side] = time.monotonic()
        except (TypeError, ValueError):
            self.status_at.pop(side, None)

    def unavailable_reason(self, side, *, recovery=False):
        status = self.status.get(side, {})
        stamp = status.get('stamp_ns')
        if (time.monotonic() - self.status_at.get(side, -float('inf')) > .5
                or (stamp is not None and not -.05 <= (self.get_clock().now().nanoseconds - stamp)*1e-9 <= .5)):
            return 'driver status missing/stale'
        allowed = ('ready', 'active', 'recovering', 'limit_locked') if recovery else ('ready', 'active')
        if status['state'] not in allowed:
            return status.get('reason') or status['state']
        if not self.feedback_ready(side):
            return self.feedback_errors.get(side, 'feedback missing/stale or subscriber missing')
        if not recovery:
            return self.refused.get(side, '')
        return ''

    def on_state(self, side, msg):
        try:
            if not msg.name:
                raise ValueError('feedback must include joint names')
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp and not -.05 <= (self.get_clock().now().nanoseconds - stamp)*1e-9 <= self.state_timeout:
                raise ValueError('feedback timestamp stale or in the future')
            self.positions[side] = canonical_positions(msg.name, msg.position, joint_names(side))
            self.received_at[side] = time.monotonic()
            self.feedback_errors.pop(side, None)
        except ValueError as error:
            self.feedback_errors[side] = str(error)
            self.received_at.pop(side, None)

    def feedback_ready(self, side):
        return (
            side in self.received_at
            and time.monotonic() - self.received_at[side] <= self.state_timeout
            and self.command_publishers[side].get_subscription_count() > 0
        )

    def ready(self, side):
        return not self.unavailable_reason(side)

    def require_ready(self, sides=None, *, recovery=False):
        sides = self.sides if sides is None else sides
        for side in sides:
            detail = self.unavailable_reason(side, recovery=recovery)
            if detail:
                raise RuntimeError(f'{side}: {detail}')

    def send(self, targets, velocities=None, torques=None):
        self.require_ready(targets)
        # Validate both sides before publishing either one.
        checked = {s: (validate_positions(q) if self.limits is None
                       else bounded_positions(s, q, self.limits)) for s, q in targets.items()}
        stamp = self.get_clock().now().to_msg()
        for side, positions in checked.items():
            msg = JointState()
            msg.header.stamp = stamp
            msg.name = list(joint_names(side))
            msg.position = positions
            # Optional feedforward. The driver rejects it unless mit_feedforward is set.
            if velocities is not None:
                msg.velocity = validate_positions(velocities[side])
            if torques is not None:
                msg.effort = validate_positions(torques[side])
            self.command_publishers[side].publish(msg)
            self.sent_stamp[side] = stamp.sec * 10**9 + stamp.nanosec
        return stamp.sec * 10**9 + stamp.nanosec
