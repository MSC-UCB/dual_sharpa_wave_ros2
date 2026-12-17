"""Offline SDK test doubles. Never import the official SDK or discover devices."""

from types import SimpleNamespace
import json
import math
import time

import pytest


class FakeSdk:
    def __init__(self):
        self.calls = []
        self.fail = None
        self.code = 7
        self.degrees = [float(i) for i in range(22)]
        self.devices = ['unrelated-device', 'RIGHT-SERIAL', 'LEFT-SERIAL']
        self.now = 0.0
        self.ControlMode = SimpleNamespace(POSITION='POSITION', MIT='MIT')
        self.HandSide = SimpleNamespace(LEFT='left', RIGHT='right')
        self.side = 'left'
        self.seq = 0
        self.frozen = False
        self.mode = 'POSITION'
        self.parameters = {'force_feedback_source': 0, 'mit_kp': [8.0] * 22,
                           'mit_kd': [0.1] * 22}
        self.ControlSource = SimpleNamespace(SDK='SDK')
        self.SharpaWaveManager = SimpleNamespace(get_instance=lambda: self)

    def clock(self):
        return self.now

    def sleep(self, duration):
        self.now += duration

    def record(self, operation, *args):
        self.calls.append((operation, *args))
        if self.fail == operation:
            raise RuntimeError(f'{operation} exception')

    def get_all_device_sn(self):
        self.record('discover')
        return self.devices

    def connect(self, serial, *, skip_tactile=False):
        self.record('connect', serial)
        return self

    def disconnect(self, serial):
        self.record('disconnect', serial)

    def status(self, operation, *args):
        self.record(operation, *args)
        return SimpleNamespace(code=self.code if self.fail == operation + '_status' else 0,
                               message='injected status')

    def set_control_mode(self, value):
        self.mode = value
        return self.status('mode', value)

    def get_control_mode(self):
        return self.status('read_mode'), self.mode

    def get_parameter(self, names):
        return self.status('parameters', list(names)), json.dumps(
            {name: self.parameters[name] for name in names if name in self.parameters})

    def set_parameter(self, payload):
        values = json.loads(payload)
        status = self.status('gain_write', values)
        if not status.code:
            self.parameters.update(values)
        return status

    def set_mit_control(self, positions, velocities, torques):
        return self.status('mit_write', list(positions), list(velocities), list(torques))

    def set_speed_coeff(self, value):
        return self.status('speed', value)

    def set_current_coeff(self, value):
        return self.status('current', value)

    def set_control_source(self, value):
        return self.status('source', value)

    def start(self):
        self.record('start')
        return self.fail != 'start_false'

    def stop(self):
        self.record('stop')
        return self.fail != 'stop_false'

    def set_joint_position(self, positions, interpolation):
        return self.status('write', list(positions), interpolation)

    def get_device_info(self):
        return SimpleNamespace(hand_side=self.side, firmware_version='fake', control_mode=self.mode)

    def get_states(self):
        status, q = self.get_joint_position_degree()
        if status.code:
            raise RuntimeError('read failure')
        if not self.frozen:
            self.seq = (self.seq + 1) % 65536
        return SimpleNamespace(angles=list(map(math.radians, q)), sequence=self.seq,
                               timestamp=self.seq * 2000, host_recv_time_us=time.time_ns() // 1000)

    def get_joint_position_degree(self):
        return self.status('read'), self.degrees.copy()


@pytest.fixture
def fake_sdk():
    return FakeSdk()
