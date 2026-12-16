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
        frame = message.header.frame_id
        if not frame:
            return
        self.frames[stream] = (stamp_ns, frame, message)
        if len(self.frames) == 3 and len({(t, f) for t, f, _ in self.frames.values()}) == 1:
            self.snapshot = tuple(self.frames[key][2] for key in ('rgb', 'depth', 'info'))
