#!/usr/bin/env python3
"""별도 비전 환경에서 스캔 영상의 모든 품목 마스크를 저장한다.

--weights 를 여러 번 주면 모델을 차례로 돌려 결과를 합친다 (공구상자 A/B 모델 + 진열대 3종 모델).
각 기록: class · confidence · mask(npy 파일명) · model(가중치 파일명).
"""
import argparse
import json
from pathlib import Path

import numpy as np
from ultralytics import YOLO

KNOWN_CLASSES = ('toolbox_A', 'toolbox_B', 'bulb_box', 'engine_oil', 'washer_fluid')

parser = argparse.ArgumentParser()
parser.add_argument('--image', required=True)
parser.add_argument('--weights', required=True, action='append', help='여러 번 지정 가능')
parser.add_argument('--output', required=True)
parser.add_argument('--confidence', type=float, default=0.15)
args = parser.parse_args()

output = Path(args.output)
output.mkdir(parents=True, exist_ok=True)
records = []
index = 0
for weights in args.weights:
    model = YOLO(weights, task='segment')
    result = model.predict(args.image, conf=args.confidence, retina_masks=True, verbose=False)[0]
    if result.masks is None:
        continue
    for mask, cls, confidence in zip(result.masks.data, result.boxes.cls, result.boxes.conf):
        name = model.names[int(cls)]
        if name not in KNOWN_CLASSES:
            continue
        filename = f'mask_{index:03d}.npy'
        index += 1
        np.save(output / filename, mask.cpu().numpy() > 0.5)
        records.append({'class': name, 'confidence': float(confidence), 'mask': filename,
                        'model': Path(weights).name})
(output / 'detections.json').write_text(json.dumps(records, indent=2), encoding='utf-8')
