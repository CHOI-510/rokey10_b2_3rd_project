"""Collect one coherent RGB-D sample scoped to a capture request."""


class CaptureGate:
    def __init__(self, request_ns):
        self.request_ns = request_ns
        self.frames = {}
        self.snapshot = None

    def receive(self, stream, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if self.snapshot is not None or stamp_ns <= self.request_ns:
            return
        self.frames[stream] = (stamp_ns, message)
        if len(self.frames) == 3 and len({time for time, _ in self.frames.values()}) == 1:
            self.snapshot = tuple(self.frames[key][1] for key in ('rgb', 'depth', 'info'))
