"""판매품 윗면 관측 계산: 합성 깊이 영상에서 윗면 z · 중심을 되찾는다 (ROS 환경에서 실행)."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

pytest.importorskip('rclpy')
from repair_vision.manipulation.detect_server import retail_top_pose  # noqa: E402

INFO = NS(k=[600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0])
# 카메라: base_link (0, 0, 1.0) 에서 +x 를 수평으로 본다 (광학계 z=전방, y=아래)
TF = NS(translation=NS(x=0.0, y=0.0, z=1.0), rotation=NS(x=-0.5, y=0.5, z=-0.5, w=0.5))


def front_face(distance=0.8, width=0.10, height=0.20, top=0.95):
    depth = np.zeros((480, 640), np.float32)
    u = slice(int(320 - 600 * width / 2 / distance), int(320 + 600 * width / 2 / distance))
    v = slice(int(240 + 600 * (1.0 - top) / distance), int(240 + 600 * (1.0 - top + height) / distance))
    depth[v, u] = distance
    return depth, depth > 0


def test_front_face_gives_top_height_and_center_behind_the_face():
    depth, mask = front_face()
    x, y, z, _ = retail_top_pose([('engine_oil', mask, 0.9)], 'engine_oil', depth, INFO, TF, (0.10, 0.07, 0.20))
    assert z == pytest.approx(0.95, abs=0.01) and abs(y) < 0.02 and 0.8 < x < 0.88


def test_low_confidence_or_other_item_fails_closed():
    depth, mask = front_face()
    for instances in ([('engine_oil', mask, 0.2)], [('washer_fluid', mask, 0.9)], []):
        with pytest.raises(ValueError):
            retail_top_pose(instances, 'engine_oil', depth, INFO, TF, (0.10, 0.07, 0.20))
