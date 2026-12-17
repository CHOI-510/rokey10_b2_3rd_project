from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np

from repair_vision.core import inference_engine


def test_reserved_region_selects_lower_confidence_instance(monkeypatch):
    masks = np.zeros((2, 8, 8), dtype=bool)
    masks[0, :3, :3] = True
    masks[1, 5:, 5:] = True
    predictions = MagicMock()
    predictions.__len__.return_value = len(masks)
    predictions.data.cpu.return_value.numpy.return_value = masks
    result = SimpleNamespace(
        masks=predictions,
        boxes=SimpleNamespace(conf=SimpleNamespace(
            cpu=lambda: SimpleNamespace(numpy=lambda: np.array([0.97, 0.91])))),
    )
    model = SimpleNamespace(names={0: 'toolbox_A'}, predict=lambda *args, **kwargs: [result])
    monkeypatch.setattr(inference_engine, '_get', lambda *args: model)

    rgb = np.zeros((8, 8, 3), dtype=np.uint8)
    default, _, _ = inference_engine.predict(rgb, 'toolbox_A')
    selected, confidence, _ = inference_engine.predict(rgb, 'toolbox_A', region=masks[1])
    missing, missing_confidence, _ = inference_engine.predict(
        rgb, 'toolbox_A', region=np.zeros((8, 8), dtype=bool))

    np.testing.assert_array_equal(default, masks[0])
    np.testing.assert_array_equal(selected, masks[1])
    assert confidence == 0.91
    assert not missing.any()
    assert missing_confidence == 0
