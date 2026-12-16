#!/usr/bin/env python3
"""별도 비전 환경(ultralytics)에서 진열대 정면 영상의 retail_3cls 마스크를 저장한다.

toolbox_grasp/scan_inference.py 와 같은 출력 형식 (detections.json + mask_*.npy). 클래스는 --classes 로 받는다.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from ultralytics import YOLO

parser = argparse.ArgumentParser()
parser.add_argument('--image', required=True)
parser.add_argument('--weights', required=True)
parser.add_argument('--output', required=True)
parser.add_argument('--confidence', type=float, default=0.15)
parser.add_argument('--classes', default='bulb_box,engine_oil,washer_fluid')
args = parser.parse_args()

wanted = set(args.classes.split(','))
model = YOLO(args.weights, task='segment')
unknown = wanted - set(model.names.values())
if unknown:
    raise SystemExit(f'weights 에 없는 클래스: {sorted(unknown)} (모델 클래스 {sorted(model.names.values())})')
result = model.predict(args.image, conf=args.confidence, retina_masks=True, verbose=False)[0]
output = Path(args.output)
output.mkdir(parents=True, exist_ok=True)
records = []
if result.masks is not None:
    for index, (mask, cls, confidence) in enumerate(zip(result.masks.data, result.boxes.cls, result.boxes.conf)):
        name = model.names[int(cls)]
        if name not in wanted:
            continue
        filename = f'mask_{index:03d}.npy'
        np.save(output / filename, mask.cpu().numpy() > 0.5)
        records.append({'class': name, 'confidence': float(confidence), 'mask': filename})
(output / 'detections.json').write_text(json.dumps(records, indent=2), encoding='utf-8')
