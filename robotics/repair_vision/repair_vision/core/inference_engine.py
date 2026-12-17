"""한 프레임용 마스크 추론 함수: predict(rgb, cls) -> (mask HxW bool, conf, meta).

- 입력 rgb: HxWx3 uint8 (RGB 순서). 예: 손목 D455 640x403.
- 모델이 640x640 으로 학습돼 있어 letterbox 후 추론하고, 마스크는 입력 원본 해상도로 되돌려 준다.
- 같은 클래스가 여럿이면 기본은 'conf' 최고 하나 (select='largest' 면 마스크 픽셀이 가장 큰 것). 선택 기준은 meta 에 기록.
- 대상 클래스가 없으면 (빈 마스크, 0.0, meta) 를 돌려준다.
"""
import os

import numpy as np


def YOLO(weights):
    from ultralytics import YOLO as load_model

    return load_model(weights)

DEFAULT_W = os.path.expanduser('~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt')
_MODEL = {}


def _get(weights, device):
    weights = os.path.realpath(os.path.expanduser(str(weights)))
    device = str(device)
    k = (weights, device)
    if k not in _MODEL:
        _MODEL[k] = YOLO(weights)
    return _MODEL[k]


def predict(rgb, cls, weights=DEFAULT_W, conf=0.1, imgsz=640, device='cpu', select='conf', *, region=None):
    m = _get(weights, device)
    names = m.names
    cid = next((i for i, n in names.items() if n == cls), None)
    if cid is None:
        raise ValueError(f'알 수 없는 클래스: {cls} (가능: {sorted(names.values())})')
    h, w = rgb.shape[:2]
    bgr = np.ascontiguousarray(rgb[..., ::-1])
    res = m.predict(bgr, imgsz=imgsz, conf=conf, classes=[cid], device=device, retina_masks=True, verbose=False)[0]
    meta = {'select': select, 'n_candidates': 0, 'conf_floor': conf, 'imgsz': imgsz, 'device': device}
    if res.masks is None or len(res.masks) == 0:
        return np.zeros((h, w), bool), 0.0, meta
    masks = res.masks.data.cpu().numpy() > 0.5          # retina_masks=True → 입력 원본 해상도
    confs = res.boxes.conf.cpu().numpy()
    if select == 'all':                                 # 판매품 앞줄 선택처럼 모든 개체가 필요한 호출
        meta['instances'] = [(mk, float(c)) for mk, c in zip(masks, confs)]
    meta['n_candidates'] = int(len(confs))
    meta['candidates'] = [{'conf': round(float(c), 3), 'px': int(mk.sum())} for c, mk in zip(confs, masks)]
    if region is not None:
        if region.shape != masks.shape[1:]:
            import cv2
            region = cv2.resize(region.astype(np.uint8), (masks.shape[2], masks.shape[1]),
                                interpolation=cv2.INTER_NEAREST) > 0
        support = (masks & region).sum(axis=(1, 2))
        eligible = (support > 0) & (2 * support > masks.sum(axis=(1, 2)))
        if not eligible.any():
            return np.zeros((h, w), bool), 0.0, meta
        i = int(np.argmax(np.where(eligible, confs, -np.inf)))
    else:
        i = int(np.argmax(confs)) if select in ('conf', 'all') else int(np.argmax([mk.sum() for mk in masks]))
    mk = masks[i]
    if mk.shape != (h, w):
        import cv2
        mk = cv2.resize(mk.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
    return mk, float(confs[i]), meta
