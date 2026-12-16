from types import SimpleNamespace

from repair_vision.core.frame_buffer import CaptureGate


def message(stamp, frame="camera_optical"):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=0, nanosec=stamp)))


def test_capture_rejects_stale_and_mismatched_frames():
    gate = CaptureGate(10)
    for stream, stamp in [('rgb', 10), ('depth', 11), ('info', 12), ('rgb', 12)]:
        gate.receive(stream, message(stamp))
    assert gate.snapshot is None
    gate.receive('depth', message(12, 'wrong_frame'))
    assert gate.snapshot is None
    gate.receive('depth', message(12))
    assert [frame.header.stamp.nanosec for frame in gate.snapshot] == [12, 12, 12]
    gate.receive('rgb', message(13))
    assert gate.snapshot[0].header.stamp.nanosec == 12
