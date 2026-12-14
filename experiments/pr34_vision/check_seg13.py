"""Jazzy DDS regression with synthetic images and a stand-in YOLO model."""
import io
import json
import runpy
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
import uuid
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

VISION = Path(__file__).resolve().parents[2] / 'repair_vision' / 'synthetic'
BGR = np.arange(1, 13, dtype=np.uint8).reshape(2, 2, 3)
calls = []


class Model:
    names = {4: 'front_bumper'}

    def __init__(self, weights):
        pass

    def predict(self, image, **kwargs):
        calls.append((image.copy(), kwargs))
        if 'classes' not in kwargs:
            return [SimpleNamespace(plot=lambda **_: image, boxes=[])]
        if kwargs['conf'] > 0.9:
            return [SimpleNamespace(masks=None)]

        def tensor(values):
            return SimpleNamespace(cpu=lambda: SimpleNamespace(numpy=lambda: np.array(values)))

        masks = np.zeros((2, 2, 2))
        masks[0, 0, 0] = 1
        masks[1, :, :] = 1
        return [SimpleNamespace(
            masks=Masks(data=tensor(masks)),
            boxes=SimpleNamespace(conf=tensor([0.8, 0.4])),
        )]


class Masks(SimpleNamespace):
    def __len__(self):
        return len(self.data.cpu().numpy())


class Seg13Checks(unittest.TestCase):
    def test_ros_image_transport(self):
        namespace = f'pr34_{uuid.uuid4().hex}'
        topic = f'/{namespace}/rgb'
        overlay = f'/{namespace}/overlay'
        init = rclpy.init

        def exercise(node):
            probe = Node('probe', namespace=f'/{namespace}')
            overlays = []
            probe.create_subscription(Image, overlay, overlays.append, 10)

            def wait_until(condition):
                deadline = time.monotonic() + 5
                while not condition():
                    self.assertLess(time.monotonic(), deadline, 'ROS sample or match timed out')
                    executor.spin_once(timeout_sec=0.05)

            def send(pub, encoding, width, height, step, data, valid=True):
                tag = uuid.uuid4().hex
                msg = Image(width=width, height=height, step=step, encoding=encoding, data=data)
                msg.header.frame_id = tag
                before = len(calls)
                pub.publish(msg)
                if valid:
                    wait_until(lambda: any(o.header.frame_id == tag for o in overlays))
                    received = next(o for o in overlays if o.header.frame_id == tag)
                    self.assertEqual((received.width, received.height, received.step, received.encoding),
                                     (2, 2, 6, 'bgr8'))
                    self.assertEqual(bytes(received.data), BGR.tobytes())
                    self.assertEqual(len(calls), before + 1)
                    np.testing.assert_array_equal(calls[-1][0], BGR)
                else:
                    wait_until(lambda: tag in seen)
                    self.assertEqual(len(calls), before)

            executor = SingleThreadedExecutor()
            executor.add_node(node)
            executor.add_node(probe)
            # Count callbacks so a dropped malformed sample cannot pass the test.
            subscription = node.sub
            original = subscription.callback
            seen = []

            def track(msg):
                original(msg)
                seen.append(msg.header.frame_id)

            subscription.callback = track

            try:
                for reliability in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
                    pub = probe.create_publisher(Image, topic, QoSProfile(depth=10, reliability=reliability))
                    wait_until(lambda: pub.get_subscription_count() == 1 and
                               node.pub.get_subscription_count() == 1)
                    rgb = BGR[..., ::-1]
                    send(pub, 'rgb8', 2, 2, 6, rgb.tobytes())
                    send(pub, 'rgb8', 2, 2, 7, b''.join(row.tobytes() + b'\xff' for row in rgb))
                    for encoding, pixels in (
                        ('bgr8', BGR),
                        ('rgba8', np.dstack((rgb, np.full((2, 2), 99, np.uint8)))),
                        ('bgra8', np.dstack((BGR, np.full((2, 2), 99, np.uint8)))),
                    ):
                        send(pub, encoding, 2, 2, pixels.shape[2] * 2 + 1,
                             b''.join(row.tobytes() + b'\xff' for row in pixels))
                    for width, height, step, data in (
                        (0, 2, 6, bytes(12)), (2, 0, 6, b''),
                        (2, 2, 5, bytes(10)), (2, 2, 6, bytes(11)), (2, 2, 6, bytes(13)),
                    ):
                        before = len(seen)
                        send(pub, 'rgb8', width, height, step, data, valid=False)
                        self.assertEqual(len(seen), before + 1)
                        self.assertFalse(any(o.header.frame_id == seen[-1] for o in overlays))
                        send(pub, 'rgb8', 2, 2, 6, rgb.tobytes())
                    print(f'{reliability.name}: 10 overlays, 5 malformed callbacks, 5 recoveries', flush=True)
                    probe.destroy_publisher(pub)
            finally:
                executor.shutdown()
                probe.destroy_node()

        with patch.dict(sys.modules, ultralytics=SimpleNamespace(YOLO=Model)):
            with patch.object(sys, 'argv', [str(VISION / 'predict_seg13.py'), '--ros-topic', topic]):
                with patch.object(rclpy, 'init', lambda: init(args=[
                    '--ros-args', '-r', f'seg13/overlay:={overlay}',
                    '-r', f'__node:={namespace}_viewer',
                ])), patch.object(rclpy, 'spin', exercise):
                    with self.assertRaises(SystemExit) as exit_code:
                        runpy.run_path(str(VISION / 'predict_seg13.py'))
                    self.assertEqual(exit_code.exception.code, 0)
        print(f'RMW={rclpy.get_rmw_implementation_identifier()}', flush=True)

    def test_predict_api(self):
        with patch.dict(sys.modules, ultralytics=SimpleNamespace(YOLO=Model)):
            api = runpy.run_path(str(VISION / 'seg13_predict_api.py'))
        rgb = np.zeros((403, 640, 3), np.uint8)
        rgb[..., 0] = 12
        for select, confidence, count in [('conf', 0.8, 2), ('largest', 0.4, 2), ('conf', 0.0, 0)]:
            mask, score, meta = api['predict'](
                rgb, 'front_bumper', weights='stub.pt', device='cpu', imgsz=640,
                conf=0.1 if count else 0.99, select=select,
            )
            self.assertEqual((mask.shape, mask.dtype), ((403, 640), np.dtype(bool)))
            self.assertEqual((score, meta['select'], meta['n_candidates']), (confidence, select, count))
            self.assertEqual(mask.any(), count > 0)
            self.assertEqual(mask.all(), select == 'largest')
            image, kwargs = calls[-1]
            self.assertEqual((image[0, 0].tolist(), kwargs['classes'], kwargs['retina_masks']),
                             ([0, 0, 12], [4], True))
        with self.assertRaisesRegex(ValueError, '알 수 없는 클래스'):
            api['predict'](rgb, 'unknown', weights='stub.pt')

    def test_dataset_conversion(self):
        with tempfile.TemporaryDirectory(prefix='pr34-dataset-') as directory:
            raw, out = (Path(directory) / name for name in ('raw', 'out'))
            for name in ('meta', 'rgb', 'mask'):
                (raw / name).mkdir(parents=True)
            cmd = [sys.executable, str(VISION / 'convert_yolo.py'), '--raw', str(raw), '--out', str(out)]
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 2)
            self.assertIn('원본 데이터셋에 프레임이 없습니다', result.stderr)
            self.assertFalse(out.exists())
            mask = np.zeros((16, 16), np.uint8)
            mask[2:14, 2:14] = 1
            self.assertTrue(cv2.imwrite(str(raw / 'mask/frame.png'), mask))
            self.assertTrue(cv2.imwrite(str(raw / 'rgb/frame.png'), np.zeros((16, 16, 3), np.uint8)))
            (raw / 'meta/frame.json').write_text(json.dumps({
                'seed': 0, 'scene': 1, 'view': 0, 'frame': 'frame', 'group': 'test',
                'instances': [{'class': 'front_bumper', 'id': 1, 'pixels': 144}],
            }))
            with self.subTest(output='new', reason='minimum area'):
                result = subprocess.run(cmd + ['--min-area', '145'], capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn('유효한 폴리곤이 없습니다', result.stderr)
                self.assertFalse(out.exists())

            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('  4: front_bumper', (out / 'data.yaml').read_text())
            label = next((out / 'labels').glob('*/*.txt'))
            self.assertEqual(label.read_text().split()[0], '4')

            # The mask still passes the area filter, but approximation removes its polygon.
            with self.subTest(output='existing', reason='degenerate contour'):
                before = {path.relative_to(out): path.read_bytes() if path.is_file() else None
                          for path in out.rglob('*')}
                result = subprocess.run(cmd + ['--eps', '100'], capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn('유효한 폴리곤이 없습니다', result.stderr)
                after = {path.relative_to(out): path.read_bytes() if path.is_file() else None
                         for path in out.rglob('*')}
                self.assertEqual(after, before)

            # Simulate a copy that writes a file and then runs out of space.
            copytree = shutil.copytree

            def interrupted_copy(src, dst, *args, **kwargs):
                if kwargs.get('dirs_exist_ok'):
                    self.assertTrue((Path(src) / 'manifest.json').exists())
                    (Path(dst) / 'data.yaml').write_bytes(b'partial copy')
                    raise OSError('simulated copy failure')
                return copytree(src, dst, *args, **kwargs)

            with (patch.object(sys, 'argv', cmd[1:]),
                  patch('shutil.copytree', side_effect=interrupted_copy),
                  redirect_stdout(io.StringIO())):
                with self.assertRaisesRegex(OSError, 'simulated copy failure'):
                    runpy.run_path(str(VISION / 'convert_yolo.py'), run_name='__main__')
            self.assertEqual(after, {
                path.relative_to(out): path.read_bytes() if path.is_file() else None
                for path in out.rglob('*')
            })
            self.assertEqual(set(Path(directory).iterdir()), {raw, out})

            extra = out / 'review.txt'
            extra.write_text('keep')
            label.write_text('previous label')
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(label.read_text().split()[0], '4')
            self.assertEqual(extra.read_text(), 'keep')
            self.assertEqual(set(Path(directory).iterdir()), {raw, out})


if __name__ == '__main__':
    unittest.main(verbosity=2)
