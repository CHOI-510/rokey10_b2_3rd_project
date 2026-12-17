"""CPU 전용 YOLO26s-seg 추론 브릿지 (GPU VRAM 0 MiB 사용).

Isaac Sim(Python 3.11) 환경에는 ultralytics가 없고, 공유 RTX 4060 Ti(8 GB)에서
다른 세션과 VRAM 충돌을 막기 위해 별도 seg13 가상환경에서 CUDA_VISIBLE_DEVICES=""로
서브프로세스 추론을 수행한다.
"""
import json
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[3]
_REPO_MODEL_WEIGHTS = _REPO_ROOT / 'robotics/repair_vision' / 'models' / 'best.pt'
_LEGACY_LOCAL_WEIGHTS = '~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt'


def resolve_default_weights(env=None, repo_weights: Path = _REPO_MODEL_WEIGHTS) -> str:
    env_map = os.environ if env is None else env
    env_val = env_map.get('COBOT3_SEG13_WEIGHTS')
    if env_val:
        return os.path.expanduser(env_val)
    if Path(repo_weights).is_file():
        return str(Path(repo_weights))
    return os.path.expanduser(_LEGACY_LOCAL_WEIGHTS)


SEG13_PYTHON = os.path.expanduser(
    os.environ.get('COBOT3_SEG13_PYTHON', '~/3rd_project_ws/envs/seg13/bin/python')
)
SEG13_WEIGHTS = resolve_default_weights()

_WORKER_CODE = r"""
import json, sys, numpy as np
from PIL import Image
from ultralytics import YOLO

img_path, out_mask, out_meta, weights, classes_json, conf, imgsz = sys.argv[1:8]
target_classes = json.loads(classes_json)
conf = float(conf)
imgsz = int(imgsz)

rgb = np.asarray(Image.open(img_path).convert('RGB'))
h, w = rgb.shape[:2]
bgr = np.ascontiguousarray(rgb[..., ::-1])

model = YOLO(weights)
names = model.names
cids = [i for i, n in names.items() if n in target_classes]
if not cids:
    raise ValueError(f'Unknown classes {target_classes}; available={sorted(names.values())}')

res = model.predict(
    bgr, imgsz=imgsz, conf=conf, classes=cids,
    device='cpu', retina_masks=True, verbose=False
)[0]

meta = {
    'target_classes': target_classes,
    'device': 'cpu',
    'imgsz': imgsz,
    'conf_floor': conf,
    'image_shape': [h, w],
    'n_candidates': 0,
    'selected': None,
    'candidates': [],
}

if res.masks is None or len(res.masks) == 0:
    np.save(out_mask, np.zeros((h, w), dtype=bool))
    json.dump(meta, open(out_meta, 'w'), indent=2, ensure_ascii=False)
    sys.exit(0)

masks = res.masks.data.cpu().numpy() > 0.5
confs = res.boxes.conf.cpu().numpy()
cls_ids = res.boxes.cls.cpu().numpy().astype(int)

cands = []
for idx, (mk, c, cid) in enumerate(zip(masks, confs, cls_ids)):
    px = int(mk.sum())
    cands.append({
        'idx': idx,
        'class': names[int(cid)],
        'conf': round(float(c), 4),
        'pixels': px,
        'area_ratio': round(px / float(h * w), 4),
    })
meta['n_candidates'] = len(cands)
meta['candidates'] = cands

# 신뢰도 * sqrt(면적비)로 큰 주 대상(범퍼)을 안정적으로 선택
best_i = max(range(len(cands)), key=lambda i: cands[i]['conf'] * (cands[i]['area_ratio'] ** 0.25))
mk = masks[best_i]
if mk.shape != (h, w):
    mk = np.asarray(Image.fromarray((mk.astype(np.uint8) * 255)).resize((w, h), Image.NEAREST)) > 127
meta['selected'] = cands[best_i]
np.save(out_mask, mk.astype(bool))
json.dump(meta, open(out_meta, 'w'), indent=2, ensure_ascii=False)
"""


def validate_model_paths(weights: str = SEG13_WEIGHTS, python_bin: str = SEG13_PYTHON):
    if not os.path.isfile(weights):
        raise FileNotFoundError(f'seg13 weights not found: {weights}')
    if not os.path.isfile(python_bin):
        raise FileNotFoundError(f'seg13 python not found: {python_bin}')


def predict_mask_cpu(
    rgb: np.ndarray,
    target_classes=('front_bumper', 'rear_bumper'),
    conf: float = 0.15,
    imgsz: int = 640,
    weights: str = SEG13_WEIGHTS,
    python_bin: str = SEG13_PYTHON,
    timeout_s: float = 60.0,
):
    """RGB uint8(H,W,3) 이미지에서 CPU 전용 YOLO26s-seg 마스크를 추론한다.

    Returns:
        (mask_bool (H,W), conf_float, detected_class_or_None, meta_dict)
    """
    from PIL import Image

    validate_model_paths(weights, python_bin)

    with tempfile.TemporaryDirectory(prefix='seg13_cpu_') as td:
        img_path = os.path.join(td, 'input.png')
        mask_path = os.path.join(td, 'mask.npy')
        meta_path = os.path.join(td, 'meta.json')
        Image.fromarray(np.asarray(rgb[:, :, :3], dtype=np.uint8)).save(img_path)

        env = os.environ.copy()
        env['CUDA_VISIBLE_DEVICES'] = ''
        env.pop('PYTHONPATH', None)
        cmd = [
            python_bin, '-c', _WORKER_CODE,
            img_path, mask_path, meta_path, weights,
            json.dumps(list(target_classes)), str(conf), str(imgsz),
        ]
        proc = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=timeout_s)
        if proc.returncode != 0:
            raise RuntimeError(
                f'seg13 CPU inference failed (rc={proc.returncode}): {proc.stderr[-600:]}'
            )

        mask = np.load(mask_path)
        meta = json.load(open(meta_path))
        sel = meta.get('selected')
        if sel is None:
            return mask, 0.0, None, meta
        return mask, float(sel['conf']), str(sel['class']), meta


def render_mask_overlay(rgb: np.ndarray, mask: np.ndarray, label: str = '', color=(0, 220, 120)) -> np.ndarray:
    """마스크 윤곽·반투명 오버레이 이미지를 생성한다 (시각 보고용)."""
    out = np.asarray(rgb[:, :, :3], dtype=np.float32).copy()
    if mask is not None and mask.any():
        c = np.array(color, dtype=np.float32)
        out[mask] = 0.58 * out[mask] + 0.42 * c
        # 2px 경계 강조
        edge = np.zeros_like(mask, dtype=bool)
        edge[1:, :] |= mask[1:, :] ^ mask[:-1, :]
        edge[:, 1:] |= mask[:, 1:] ^ mask[:, :-1]
        out[edge] = np.array([255, 255, 40], dtype=np.float32)
    out_u8 = np.clip(out, 0, 255).astype(np.uint8)
    if label:
        from PIL import Image, ImageDraw
        im = Image.fromarray(out_u8)
        draw = ImageDraw.Draw(im)
        draw.rectangle([6, 6, min(im.width - 6, 12 + 8 * len(label)), 28], fill=(15, 23, 42))
        draw.text((12, 10), label, fill=(255, 255, 255))
        return np.asarray(im)
    return out_u8
