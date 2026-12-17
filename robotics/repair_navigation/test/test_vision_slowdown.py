from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Transform, Twist
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from repair_navigation import vision_slowdown as vision


def command(vx=0.0, vy=0.0):
    value = Twist()
    value.linear.x, value.linear.y = vx, vy
    return value


def test_range_is_measured_from_body_in_every_direction():
    assert vision.body_distance(np.array([[1.9, 0.0], [0.0, 2.0]])) == pytest.approx(1.38)
    assert vision.body_distance(np.array([[-2.02, 0.0]])) == pytest.approx(1.5)


def test_rgbd_preserves_people_and_car_filter():
    depth = Image(width=16, height=16, encoding="32FC1", step=64,
                  data=np.full((16, 16), 1.8, dtype="<f4").tobytes())
    info = CameraInfo(width=16, height=16, k=[10., 0., 8., 0., 10., 8., 0., 0., 1.])
    transform = Transform()
    transform.rotation.w = 1.0
    for ident, expected in (("0", True), ("2", True), ("1", False)):
        detection = Detection2D()
        detection.bbox.center.position.x = detection.bbox.center.position.y = 8.0
        detection.bbox.size_x = detection.bbox.size_y = 8.0
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = ident
        detection.results.append(hypothesis)
        points = vision.object_points(Detection2DArray(detections=[detection]), depth, info, transform)
        assert bool(points.size) == expected


def make_policy(monkeypatch):
    clock = SimpleNamespace(wall=10.0, ns=1_000_000_000)
    monkeypatch.setattr(vision.time, "monotonic", lambda: clock.wall)
    node = Mock()
    node.declare_parameter.side_effect = lambda name, value: SimpleNamespace(value=value)
    node.get_clock().now.side_effect = lambda: SimpleNamespace(nanoseconds=clock.ns)
    return vision.VisionSlowdown(node, Mock()), clock


@pytest.mark.parametrize("axis,direction", [("x", -0.1), ("y", 0.1)])
def test_stop_first_then_slow_escape_from_current_observation(monkeypatch, axis, direction):
    policy, clock = make_policy(monkeypatch)
    policy.sample = (clock.ns, clock.wall, np.array([[1.65, 0.0]]))
    assert policy.apply(Twist()) == Twist()
    escape = Twist()
    setattr(escape.linear, axis, direction)
    assert getattr(policy.apply(escape).linear, axis) == pytest.approx(direction * 0.5)
    assert policy.apply(Twist()) == Twist()


@pytest.mark.parametrize("lost_by", ["empty_detection", "stale"])
def test_loss_releases_without_latching_old_class_and_recovers_smoothly(monkeypatch, lost_by):
    policy, clock = make_policy(monkeypatch)
    request = command(vx=0.4)
    assert policy.apply(request) == request
    policy.sample = (clock.ns, clock.wall, np.array([[1.8, 0.0]]))
    assert policy.apply(request).linear.x == pytest.approx(0.2)
    if lost_by == "empty_detection":
        empty = Detection2DArray()
        empty.header.stamp.sec = 1
        empty.header.stamp.nanosec = 1
        policy.on_detections(empty)
        clock.wall += 0.1
    else:
        clock.wall += 1.1
    assert 0.2 < policy.apply(request).linear.x < 0.4
    assert policy.sample is None
    for _ in range(10):
        clock.wall += 0.1
        result = policy.apply(request)
    assert result == request
