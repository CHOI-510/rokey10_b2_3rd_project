#!/usr/bin/env python3
"""gen_seg13.py 원본(rgb/mask/meta) → YOLO-seg 데이터셋 + 변환 검증 (원본은 읽기만).

  python3 convert_yolo.py --raw <raw1> [<raw2> ...] --out <dataset_dir> --val 0.12 --test 0.12 --seed 0

- split 단위 = 장면(scene · 같은 배치의 여러 시점이 서로 다른 split 에 들어가지 않게). 모든 클래스가 val/test 에 최소
  --min-per-split 인스턴스 이상 들어가도록 장면을 먼저 배정한 뒤 나머지를 비율대로 채운다.
- 인스턴스 마스크 → 외곽 + 구멍(타이어·림) 윤곽을 0폭 다리로 이어 한 폴리곤 (Ultralytics merge_multi_segment 방식).
  폴리곤을 다시 채워 원본 마스크와 IoU 비교 (polygon_iou.csv) · 기준 미달은 목록으로 남긴다 (자동 제외하지 않음).
- --min-area 미만 인스턴스는 라벨에서 뺀다(개수 기록).
- 이미지는 JPEG(q95)로 저장 (전송량 · 원본 PNG 는 raw 에 보존).
"""
import argparse
import csv
import ctypes
import glob
import json
import os
import random
import shutil
import tempfile
from collections import Counter, defaultdict

import cv2
import numpy as np

CLASSES = ['spanner', 'socket_wrench', 'drill', 'bulb', 'front_bumper', 'rear_bumper', 'rear_left_tire', 'rear_left_rim',
           'hood', 'front_left_door', 'engine_cover', 'right_engine_rail', 'radiator_core']
CID = {c: i for i, c in enumerate(CLASSES)}


def merge_segments(segs):
    """여러 윤곽(각 Nx2)을 가장 가까운 점끼리 왕복 다리로 이어 하나로 (Ultralytics merge_multi_segment 와 같은 방식)."""
    if len(segs) == 1:
        return segs[0]
    segs = [np.asarray(s, np.float64).reshape(-1, 2) for s in segs]
    idx = [[0, 0]] * 0
    idx_list = [[] for _ in segs]
    for i in range(1, len(segs)):
        d = ((segs[i - 1][:, None, :] - segs[i][None, :, :]) ** 2).sum(-1)
        a, b = np.unravel_index(np.argmin(d), d.shape)
        idx_list[i - 1].append(a)
        idx_list[i].append(b)
    out = []
    for k in range(2):
        if k == 0:
            for i, ix in enumerate(idx_list):
                if len(ix) == 2 and ix[0] > ix[1]:
                    ix = ix[::-1]
                    segs[i] = segs[i][::-1, :]
                segs[i] = np.roll(segs[i], -ix[0], axis=0)
                segs[i] = np.concatenate([segs[i], segs[i][:1]])
                if i in (0, len(idx_list) - 1):
                    out.append(segs[i])
                else:
                    ix2 = [0, ix[1] - ix[0]]
                    out.append(segs[i][ix2[0]:ix2[1] + 1])
        else:
            for i in range(len(idx_list) - 1, -1, -1):
                if i not in (0, len(idx_list) - 1):
                    ix = idx_list[i]
                    nidx = abs(ix[1] - ix[0])
                    out.append(segs[i][nidx:])
    del idx
    return np.concatenate(out, 0)


def mask_to_polygon(binm, eps):
    cs, hier = cv2.findContours(binm.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    segs = []
    for c in cs:
        if cv2.contourArea(c) < 4 and len(c) < 6:
            continue
        a = cv2.approxPolyDP(c, eps, True).reshape(-1, 2)
        if len(a) >= 3:
            segs.append(a)
    if not segs:
        return None
    # 큰 윤곽부터 (외곽이 기준)
    segs.sort(key=lambda s: -abs(cv2.contourArea(s.astype(np.float32))))
    return merge_segments(segs)


def poly_iou(poly, binm):
    r = np.zeros(binm.shape, np.uint8)
    cv2.fillPoly(r, [np.round(poly).astype(np.int32)], 1)
    inter = np.logical_and(r, binm).sum()
    union = np.logical_or(r, binm).sum()
    return inter / max(union, 1), r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--raw', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--val', type=float, default=0.20)   # 70:20:10 (사용자 지시 2026-12-12)
    ap.add_argument('--test', type=float, default=0.10)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--min-area', type=int, default=64)
    ap.add_argument('--min-per-split', type=int, default=15)
    ap.add_argument('--eps', type=float, default=0.7, help='approxPolyDP 허용 오차(px)')
    ap.add_argument('--iou-warn', type=float, default=0.90)
    ap.add_argument('--overlays', type=int, default=40)
    args = ap.parse_args()

    frames = []
    for r in args.raw:
        for m in sorted(glob.glob(os.path.join(r, 'meta', '*.json'))):
            meta = json.load(open(m))
            meta['_raw'] = r
            meta['_scene_key'] = f"seed{meta['seed']}_s{meta['scene']}"
            frames.append(meta)
    if not frames:
        ap.error(f'원본 데이터셋에 프레임이 없습니다 (meta/*.json): {", ".join(args.raw)}')

    with tempfile.TemporaryDirectory(prefix='seg13-convert-') as staging:
        if not convert_frames(args, frames, staging):
            ap.error(f'유효한 폴리곤이 없습니다 (프레임 {len(frames)}개, --min-area {args.min_area}, --eps {args.eps})')
        publish_dataset(staging, args.out)


def publish_dataset(staging, out):
    out = os.path.abspath(out)
    parent = os.path.dirname(out)
    os.makedirs(parent, exist_ok=True)
    # Keep the candidate on the destination filesystem for the final rename.
    with tempfile.TemporaryDirectory(prefix='.seg13-publish-', dir=parent) as work:
        candidate = os.path.join(work, 'dataset')
        if not os.path.lexists(out):
            shutil.copytree(staging, candidate)
            os.rename(candidate, out)
            return

        if os.path.islink(out) or not os.path.isdir(out):
            raise ValueError(f'출력 경로가 일반 디렉터리가 아닙니다: {out}')
        shutil.copytree(out, candidate, symlinks=True)
        for root, dirs, files in os.walk(staging):
            target = os.path.join(candidate, os.path.relpath(root, staging))
            for name in dirs + files:
                if os.path.islink(os.path.join(target, name)):
                    raise ValueError(f'생성 파일과 기존 심볼릭 링크가 겹칩니다: {name}')
        shutil.copytree(staging, candidate, dirs_exist_ok=True)

        # Linux atomically exchanges two non-empty directories. After success
        # the previous output is under work and is removed with that directory.
        renameat2 = ctypes.CDLL(None, use_errno=True).renameat2
        renameat2.argtypes = (ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint)
        renameat2.restype = ctypes.c_int
        at_fdcwd, rename_exchange = -100, 2
        if renameat2(at_fdcwd, os.fsencode(candidate), at_fdcwd, os.fsencode(out), rename_exchange) != 0:
            error = ctypes.get_errno()
            raise OSError(error, os.strerror(error), out)


def convert_frames(args, frames, out):
    scenes = defaultdict(list)
    for f in frames:
        scenes[f['_scene_key']].append(f)
    sc_cls = {k: Counter(i['class'] for f in v for i in f['instances'] if i['pixels'] >= args.min_area) for k, v in scenes.items()}

    rng = random.Random(args.seed)
    keys = sorted(scenes)
    rng.shuffle(keys)
    total = Counter()
    for c in sc_cls.values():
        total.update(c)
    split_of = {}
    need = {s: {c: max(args.min_per_split, int(total[c] * frac)) for c in CLASSES} for s, frac in (('val', args.val), ('test', args.test))}
    have = {s: Counter() for s in ('val', 'test')}
    n_target = {'val': int(len(keys) * args.val), 'test': int(len(keys) * args.test)}
    # 1) 클래스 부족분을 채우는 장면 우선 배정 (희소 클래스 먼저)
    for c in sorted(CLASSES, key=lambda c: total[c]):
        for s in ('val', 'test'):
            for k in keys:
                if have[s][c] >= need[s][c]:
                    break
                if k in split_of or sc_cls[k][c] == 0:
                    continue
                split_of[k] = s
                have[s].update(sc_cls[k])
    # 2) 장면 수 비율 채우기
    for s in ('val', 'test'):
        for k in keys:
            if sum(1 for v in split_of.values() if v == s) >= n_target[s]:
                break
            if k not in split_of:
                split_of[k] = s
                have[s].update(sc_cls[k])
    for k in keys:
        split_of.setdefault(k, 'train')

    for s in ('train', 'val', 'test'):
        os.makedirs(os.path.join(out, 'images', s), exist_ok=True)
        os.makedirs(os.path.join(out, 'labels', s), exist_ok=True)
    os.makedirs(os.path.join(out, 'check'), exist_ok=True)

    iou_rows = []
    counts = {s: Counter() for s in ('train', 'val', 'test')}
    img_counts = Counter()
    dropped_small = Counter()
    manifest = []
    over_rng = random.Random(args.seed + 1)
    over_pick = set()
    by_cls_frames = defaultdict(list)
    for f in frames:
        for i in f['instances']:
            if i['pixels'] >= 2000:
                by_cls_frames[i['class']].append(f['frame'] + '|' + f['_raw'])
    for c in CLASSES:
        lst = by_cls_frames[c]
        over_rng.shuffle(lst)
        over_pick.update(lst[:max(1, args.overlays // len(CLASSES))])

    for f in frames:
        s = split_of[f['_scene_key']]
        name = f"{f['_scene_key']}_v{f['view']}"
        rgb = cv2.imread(os.path.join(f['_raw'], 'rgb', f['frame'] + '.png'))
        mask = cv2.imread(os.path.join(f['_raw'], 'mask', f['frame'] + '.png'), cv2.IMREAD_UNCHANGED)
        h, w = mask.shape
        lines = []
        polys = []
        for inst in f['instances']:
            binm = mask == inst['id']
            if binm.sum() < args.min_area:
                dropped_small[inst['class']] += 1
                continue
            poly = mask_to_polygon(binm, args.eps)
            if poly is None:
                dropped_small[inst['class']] += 1
                continue
            iou, _ = poly_iou(poly, binm)
            iou_rows.append({'split': s, 'image': name, 'class': inst['class'], 'pixels': int(binm.sum()), 'points': len(poly), 'iou': round(float(iou), 4)})
            norm = np.clip(poly / np.array([w, h]), 0, 1)
            lines.append(f"{CID[inst['class']]} " + ' '.join(f'{v:.5f}' for v in norm.reshape(-1)))
            polys.append((inst['class'], poly, iou))
            counts[s][inst['class']] += 1
        image_path = os.path.join(out, 'images', s, name + '.jpg')
        if not cv2.imwrite(image_path, rgb, [cv2.IMWRITE_JPEG_QUALITY, 95]):
            raise OSError(f'이미지 저장 실패: {image_path}')
        with open(os.path.join(out, 'labels', s, name + '.txt'), 'w') as fo:
            fo.write('\n'.join(lines) + ('\n' if lines else ''))
        img_counts[s] += 1
        manifest.append({'image': f'images/{s}/{name}.jpg', 'split': s, 'group': f['group'], 'scene_key': f['_scene_key'],
                         'raw_frame': os.path.join(f['_raw'], 'rgb', f['frame'] + '.png'), 'n_labels': len(lines)})
        if f['frame'] + '|' + f['_raw'] in over_pick:
            # 왼쪽: 원본 마스크 윤곽 · 오른쪽: YOLO 라벨 파일을 다시 읽어 그린 폴리곤
            left = rgb.copy()
            for inst in f['instances']:
                cs, _ = cv2.findContours((mask == inst['id']).astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
                cv2.drawContours(left, cs, -1, (0, 255, 0), 2)
            right = rgb.copy()
            ov = right.copy()
            for ln in lines:
                v = ln.split()
                pts = (np.array(v[1:], float).reshape(-1, 2) * [w, h]).round().astype(np.int32)
                col = tuple(int(x) for x in np.random.RandomState(int(v[0]) + 3).randint(60, 255, 3))
                cv2.fillPoly(ov, [pts], col)
                cv2.polylines(right, [pts], True, col, 2)
                cv2.putText(right, CLASSES[int(v[0])], tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            right = cv2.addWeighted(ov, 0.4, right, 0.6, 0)
            overlay_path = os.path.join(out, 'check', name + '_overlay.jpg')
            if not cv2.imwrite(overlay_path, np.hstack([left, right]), [cv2.IMWRITE_JPEG_QUALITY, 85]):
                raise OSError(f'오버레이 저장 실패: {overlay_path}')

    if not iou_rows:
        return False

    with open(os.path.join(out, 'data.yaml'), 'w') as fo:
        fo.write('path: .\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n')
        for i, c in enumerate(CLASSES):
            fo.write(f'  {i}: {c}\n')
    with open(os.path.join(out, 'check', 'polygon_iou.csv'), 'w', newline='') as fo:
        wr = csv.DictWriter(fo, fieldnames=list(iou_rows[0].keys()))
        wr.writeheader()
        wr.writerows(iou_rows)
    ious = np.array([r['iou'] for r in iou_rows])
    low = [r for r in iou_rows if r['iou'] < args.iou_warn]
    per_cls_iou = {c: round(float(np.mean([r['iou'] for r in iou_rows if r['class'] == c])), 4) if any(r['class'] == c for r in iou_rows) else None for c in CLASSES}
    missing = {s: [c for c in CLASSES if counts[s][c] == 0] for s in counts}
    summary = {'frames': len(frames), 'scenes': len(scenes), 'images': dict(img_counts),
               'scenes_per_split': dict(Counter(split_of.values())),
               'instances': {s: dict(counts[s]) for s in counts}, 'missing_classes': missing,
               'dropped_small_instances': dict(dropped_small), 'min_area_px': args.min_area,
               'polygon_iou': {'n': int(len(ious)), 'mean': round(float(ious.mean()), 4), 'p05': round(float(np.percentile(ious, 5)), 4),
                               'min': round(float(ious.min()), 4), 'below_warn': len(low), 'warn_threshold': args.iou_warn, 'per_class_mean': per_cls_iou},
               'groups_per_split': {s: dict(Counter(m['group'] for m in manifest if m['split'] == s)) for s in counts},
               'raw_dirs': args.raw, 'seed': args.seed}
    json.dump(summary, open(os.path.join(out, 'dataset_summary.json'), 'w'), indent=1)
    json.dump(manifest, open(os.path.join(out, 'manifest.json'), 'w'))
    with open(os.path.join(out, 'check', 'low_iou.json'), 'w') as fo:
        json.dump(sorted(low, key=lambda r: r['iou'])[:200], fo, indent=1)
    print(json.dumps(summary, indent=1))
    if any(missing.values()):
        print('[convert] WARNING: split 에 없는 클래스', missing)
    return True


if __name__ == '__main__':
    main()
