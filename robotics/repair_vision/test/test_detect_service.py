"""Detect service contract, model failure handling, and RGB-D/TF projection without Isaac."""
from math import sqrt
from types import SimpleNamespace

import numpy as np
import pytest
from repair_interfaces.srv import Detect
from sensor_msgs.msg import CameraInfo, Image
from repair_vision.detect_server import DetectServer


class _Logger:
    def __init__(self):
        self.lines = []

    def warn(self, message):
        self.lines.append(('warn', message))

    def error(self, message):
        self.lines.append(('error', message))

    def info(self, message):
        self.lines.append(('info', message))


class _TF:
    def lookup(self, target, source, *, timeout_sec, stamp):
        assert (target, source) == ('base_link', 'camera_optical')
        assert stamp.sec == 10
        transform = SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=1.0, y=2.0, z=0.4),
                rotation=SimpleNamespace(x=0.0, y=sqrt(0.5), z=0.0, w=sqrt(0.5)),
            ),
        )
        return transform


class _ServerHarness:
    _on_detect = DetectServer._on_detect
    _device = DetectServer._device

    def __init__(self, *, predict_fn=None, weights='/models/legacy.pt', toolbox='', retail='', fallback='off'):
        self.values = {
            'weights': weights,
            'toolbox_weights': toolbox,
            'retail_weights': retail,
            'stock_box_weights': '',
            'snapshot_timeout': 2.0,
            'conf': 0.15,
            'imgsz': 640,
            'device': 'cpu',
            'min_mask_pixels': 25,
            'depth_fallback': fallback,
        }
        self.predict_fn = predict_fn
        self.logger = _Logger()
        self.capture_calls = 0
        self.depth_fallback_calls = 0

    def get_parameter(self, name):
        return SimpleNamespace(value=self.values[name])

    def get_logger(self):
        return self.logger

    def _get_tf_channel(self, _robot_id):
        return _TF()

    def _capture_snapshot(self, *_args, toolbox=False):
        self.capture_calls += 1
        height = width = 20
        rgb = np.zeros((height, width, 3), dtype=np.uint8)
        depth = np.ones((height, width), dtype=np.float32)
        rgb_msg = Image(height=height, width=width, encoding='rgb8', step=width * 3, data=rgb.tobytes())
        depth_msg = Image(height=height, width=width, encoding='32FC1', step=width * 4, data=depth.tobytes())
        info = CameraInfo()
        info.header.frame_id = 'camera_optical'
        info.header.stamp.sec = 10
        rgb_msg.header = depth_msg.header = info.header
        info.k = [10.0, 0.0, 9.5, 0.0, 10.0, 9.5, 0.0, 0.0, 1.0]
        return rgb_msg, depth_msg, info

    def _ensure_predictor(self):
        return self.predict_fn

    def _depth_tabletop_mask(self, *_args):
        self.depth_fallback_calls += 1
        return np.ones((20, 20), dtype=bool)


def _request(item='toolbox_A', robot_id='robot1'):
    req = Detect.Request()
    req.robot_id = robot_id
    req.item = item
    return req


def test_detect_rgbd_tf_projection_returns_base_link_pose():
    def predict(rgb, cls, **kwargs):
        assert rgb.shape == (20, 20, 3)
        assert cls == 'toolbox_A'
        assert kwargs['weights'] == '/models/toolbox.pt' and kwargs['device'] == 'cpu'
        mask = np.zeros((20, 20), dtype=bool)
        mask[5:15, 5:15] = True
        return mask, 0.91, {'n_candidates': 1}

    server = _ServerHarness(predict_fn=predict, toolbox='/models/toolbox.pt')
    response = server._on_detect(_request(), Detect.Response())

    assert response.success
    assert response.pose.header.frame_id == 'robot1/base_link'
    pos = response.pose.pose.position
    assert (pos.x, pos.y, pos.z) == pytest.approx((2.055, 2.05, 0.35))
    assert response.pose.header.stamp.sec == 10
    assert server.depth_fallback_calls == 0


def test_unsupported_item_and_missing_model_fail_before_camera_snapshot():
    server = _ServerHarness(toolbox='/models/toolbox.pt', retail='')
    unsupported = server._on_detect(_request('not_an_inventory_item'), Detect.Response())
    missing = server._on_detect(_request('engine_oil'), Detect.Response())

    assert not unsupported.success and not missing.success
    assert server.capture_calls == 0


def test_yolo_load_error_and_empty_mask_fail_without_depth_fallback():
    def missing_weights(*_args, **_kwargs):
        raise FileNotFoundError('weights missing')

    server = _ServerHarness(predict_fn=missing_weights, toolbox='/models/toolbox.pt', fallback='off')
    failed_load = server._on_detect(_request(), Detect.Response())
    assert not failed_load.success and server.depth_fallback_calls == 0

    server.predict_fn = lambda rgb, cls, **kwargs: (np.zeros(rgb.shape[:2], dtype=bool), 0.0, {})
    empty_detection = server._on_detect(_request(), Detect.Response())
    assert not empty_detection.success and server.depth_fallback_calls == 0
