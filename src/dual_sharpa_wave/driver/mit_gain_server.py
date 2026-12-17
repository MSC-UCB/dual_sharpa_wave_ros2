"""Serialized gain service; uses the hand node's existing callback group."""

from dual_sharpa_wave.srv import MitGains

from dual_sharpa_wave.mit_gains import PERIOD, STEPS, gains


class GainTransition:
    def __init__(self, backend):
        self.backend = backend
        self.kp, self.kd = [], []
        self.remaining = 0
        self.message = 'Read gains to begin'
        self.failed = False

    def read(self):
        try:
            self.kp, self.kd = self.backend.read_mit_gains()
        except Exception:
            self.remaining = 0
            self.kp, self.kd = [], []
            self.failed = True
            self.message = 'Gain read failed; transition stopped'
            raise
        self.failed = False
        self.message = 'Device gains read'

    def apply(self, kp, kd):
        target = gains(kp), gains(kd)
        self.backend.require_gain_write()
        self.read()
        self.target = target
        self.remaining = STEPS if target != (self.kp, self.kd) else 0
        self.message = 'Transition accepted' if self.remaining else 'Already at target'

    def cancel(self):
        self.remaining = 0
        self.message = 'Transition stopped; gains retained'

    def step(self):
        if not self.remaining:
            return
        try:
            kp, kd = ([v + (t - v) / self.remaining for v, t in zip(current, target)]
                      for current, target in zip((self.kp, self.kd), self.target))
            if self.remaining == 1:
                kp, kd = self.target
            # The backend writes both arrays and returns verified device readback.
            self.kp, self.kd = self.backend.write_mit_gains(kp, kd)
            self.remaining -= 1
            self.message = f'{STEPS - self.remaining}/{STEPS} steps verified'
        except Exception as error:
            self.remaining = 0
            self.kp, self.kd = [], []  # Do not display stale values after an ambiguous write.
            self.failed = True
            self.message = f'Gain update stopped: {error}. Read gains before retrying.'


class MitGainServer:
    def __init__(self, node, backend, clock):
        self.node = node
        self.transition = GainTransition(backend)
        self.timer = node.create_timer(PERIOD, self.step, clock=clock)
        self.timer.cancel()
        self.service = node.create_service(MitGains, 'mit_gains', self.request)

    def request(self, request, response):
        exclusive = self.node.adjusting
        response.success = True
        try:
            if request.operation in (MitGains.Request.READ, MitGains.Request.APPLY):
                if self.node.recovering or self.node.motion_active():
                    raise RuntimeError('Stop motion and recovery before adjusting gains')
                exclusive = True
            if request.operation == MitGains.Request.READ:
                self.transition.read()
            elif request.operation == MitGains.Request.APPLY:
                self.transition.apply(request.kp, request.kd)
                if self.transition.remaining:
                    self.timer.reset()
                else:
                    self.timer.cancel()
            elif request.operation == MitGains.Request.CANCEL:
                self.transition.cancel()
                self.timer.cancel()
            elif request.operation != MitGains.Request.STATUS:
                raise ValueError('Unknown MIT gains operation')
            response.success = not self.transition.failed
            response.message = self.transition.message
        except Exception as error:
            response.success = False
            response.message = str(error)
        if exclusive:
            self.node.release_control(exclusive=True)
        self.node.publish_status()
        response.kp, response.kd = self.transition.kp, self.transition.kd
        response.remaining_steps = self.transition.remaining
        return response

    def step(self):
        # Reset before the synchronous operation: no burst of queued timer ticks.
        self.timer.reset()
        self.transition.step()
        self.node.release_control(exclusive=True)
        self.node.publish_status()
        if not self.transition.remaining:
            self.timer.cancel()
