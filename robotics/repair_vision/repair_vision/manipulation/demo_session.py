"""Drain Detect callbacks and release the old TF subscriptions at a demo boundary."""

import threading

from rclpy.clock import Clock, ClockType

from repair_common.demo_session import SessionLink


class DemoVisionSession:
    def __init__(self, server):
        self.server = server
        self.lock = threading.Lock()
        self.epoch = None
        self.active = 0
        self.drained = False
        self.open = False
        self.link = SessionLink(server, 'vision', callback_group=server.cb)
        server.create_timer(
            0.25, self.update, callback_group=server.cb,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def update(self):
        with self.lock:
            gpu = self.link.get('gpu')
            if gpu is None:
                self.open = False
                self.drained = False
                self.link.state = None
                return
            epoch, phase = gpu
            if epoch != self.epoch:
                self.epoch = epoch
                self.drained = False
                self.open = False
            if phase in ('waiting', 'stopped', 'reset'):
                if self.open:
                    self.open = False
                    self.drained = False
                if not self.active and not self.drained:
                    with self.server._tf_lock:
                        for channel in self.server._tf_channels.values():
                            self.server.destroy_subscription(channel._sub_tf)
                            self.server.destroy_subscription(channel._sub_static)
                        self.server._tf_channels.clear()
                    self.drained = True
                self.link.send(epoch, 'drained' if self.drained else 'draining')
            elif phase == 'running' and self.drained:
                self.open = True
                self.link.send(epoch, 'ready')
            else:
                self.link.send(epoch, 'starting' if self.drained else 'draining')
            self.link.heartbeat()

    def guard(self, handler):
        def request(req, res):
            with self.lock:
                epoch = self.epoch
                if not epoch or self.link.get('gpu') != (epoch, 'running') or not self.open:
                    res.success = False
                    return res
                self.active += 1
            try:
                response = handler(req, res)
                if self.link.get('gpu') != (epoch, 'running'):
                    response.success = False
                return response
            finally:
                with self.lock:
                    self.active -= 1

        return request
