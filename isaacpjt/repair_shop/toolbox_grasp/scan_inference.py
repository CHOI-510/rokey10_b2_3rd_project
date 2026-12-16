#!/usr/bin/env python3
"""별도 비전 환경에서 정면 영상의 모든 공구상자 마스크를 저장한다."""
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
args = parser.parse_args()

model = YOLO(args.weights, task='segment')
result = model.predict(args.image, conf=args.confidence, retina_masks=True, verbose=False)[0]
output = Path(args.output)
output.mkdir(parents=True, exist_ok=True)
records = []
if result.masks is not None:
    for index, (mask, cls, confidence) in enumerate(zip(result.masks.data, result.boxes.cls, result.boxes.conf)):
        name = model.names[int(cls)]
        if name not in ('toolbox_A', 'toolbox_B'):
            continue
        filename = f'mask_{index:03d}.npy'
        np.save(output / filename, mask.cpu().numpy() > 0.5)
        records.append({'class': name, 'confidence': float(confidence), 'mask': filename})
(output / 'detections.json').write_text(json.dumps(records, indent=2), encoding='utf-8')
