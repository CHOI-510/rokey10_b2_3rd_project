"""Instance segmentation for a single configured class per request."""
import numpy as np


class Segmenter:
    def __init__(self, weights, device):
        from ultralytics import YOLO

        self.model = YOLO(str(weights), task='segment')
        self.device = device

    def __call__(self, rgb, label):
        ids = [i for i, name in self.model.names.items() if name == label]
        if len(ids) != 1:
            raise ValueError(f'missing or ambiguous model class {label!r}')
        result = self.model.predict(
            np.ascontiguousarray(rgb[..., ::-1]), classes=ids, conf=0.25,
            device=self.device, retina_masks=True, verbose=False,
        )[0]
        if result.masks is None or result.boxes is None:
            raise ValueError(f'no instance for {label!r}')
        candidates = np.flatnonzero(result.boxes.cls.cpu().numpy() == ids[0])
        if len(candidates) != 1:
            raise ValueError(f'expected one visible instance of {label!r}, found {len(candidates)}')
        return result.masks.data[int(candidates[0])].cpu().numpy() > 0.5
