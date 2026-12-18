"""seg13 YOLO 분할 모델로 한 장의 RGB(+선택 깊이) 에서 지정 클래스(기본 front_bumper) 마스크를 뽑는 CLI.

보관대 3줄이 모두 동일한 Front_Bumper 에셋일 때 뒷줄(row 2·3) 대신 카메라에서 가장 가까운 맨 앞줄(row 1)을
안정적으로 고르도록 깊이(제공 시 중앙 깊이 최소) 또는 화면 하단 위치(75% 행 좌표 최대)로 전방 인스턴스를 선택한다.
"""
import argparse
import json
import os

import numpy as np

DEFAULT_W = os.path.expanduser(
    '~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt')


def _front_instance_key(mk_full: np.ndarray, conf_val: float, depth_hw: np.ndarray | None, h: int) -> tuple:
    """여러 front_bumper 후보 중 맨 앞줄(가장 가까운 인스턴스)을 고르기 위한 정렬 키 (클수록 우선)."""
    vs, us = np.nonzero(mk_full)
    if len(vs) == 0:
        return (-1e9, conf_val)
    if depth_hw is not None and depth_hw.shape == mk_full.shape:
        zc = depth_hw[vs, us]
        ok = np.isfinite(zc) & (zc > 0.40) & (zc < 6.0)
        if int(ok.sum()) >= 100:
            med_d = float(np.median(zc[ok]))
            # 15 cm 단위 깊이 버킷으로 맨 앞줄(약 2.1m)이 뒷줄(약 3.3m, 4.5m)을 항상 이기게 함
            return (-round(med_d / 0.15), round(conf_val, 3))
    v_p75 = float(np.percentile(vs, 75)) / max(1, h)
    return (round(v_p75, 2), round(conf_val, 3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rgb', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--depth', default='', help='선택: HxW float32 깊이 .npy (다중 줄 전방 범퍼 우선 선택용)')
    ap.add_argument('--cls', default='front_bumper')
    ap.add_argument('--weights', default=os.environ.get('COOP_SEG_WEIGHTS', DEFAULT_W))
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--crop-frac', type=float, default=0.62)
    a = ap.parse_args()
    import cv2
    from ultralytics import YOLO
    bgr = cv2.imread(a.rgb, cv2.IMREAD_COLOR)
    h, w = bgr.shape[:2]
    depth_hw = np.load(a.depth) if (a.depth and os.path.exists(a.depth)) else None
    m = YOLO(a.weights)
    cid = next((i for i, n in m.names.items() if n == a.cls), None)
    if cid is None:
        raise SystemExit(f'알 수 없는 클래스 {a.cls}')
    views = [('full', 0, 0, w, h)]
    cw, ch = int(w * a.crop_frac), int(h * a.crop_frac)
    views.append(('center_crop', (w - cw) // 2, (h - ch) // 2, cw, ch))
    meta = {'cls': a.cls, 'weights': a.weights, 'views': []}
    mask, conf = np.zeros((h, w), bool), 0.0
    best_view_key = None
    for name, x0, y0, vw, vh in views:
        im = bgr[y0:y0 + vh, x0:x0 + vw]
        res = m.predict(im, imgsz=640, conf=a.conf, device=a.device, retina_masks=True, verbose=False)[0]
        vinfo = {'view': name, 'box': [x0, y0, vw, vh], 'all_classes': [], 'best_conf': 0.0}
        if res.masks is not None and len(res.masks):
            masks = res.masks.data.cpu().numpy() > 0.5
            cls = res.boxes.cls.cpu().numpy().astype(int)
            confs = res.boxes.conf.cpu().numpy()
            vinfo['all_classes'] = [{'cls': m.names[int(c)], 'conf': round(float(s_), 3)} for c, s_ in zip(cls, confs)]
            idx = [i for i, c in enumerate(cls) if c == cid]
            if idx:
                top_c = max(float(confs[k]) for k in idx)
                # 신뢰도가 충분하고 면적이 300px 이상인 후보 중 가장 앞줄(가까운) 범퍼를 선택
                cand_masks = []
                for k in idx:
                    mk = masks[k]
                    if mk.shape != (vh, vw):
                        mk = cv2.resize(mk.astype(np.uint8), (vw, vh), interpolation=cv2.INTER_NEAREST) > 0
                    full_mk = np.zeros((h, w), bool)
                    full_mk[y0:y0 + vh, x0:x0 + vw] = mk
                    if int(full_mk.sum()) >= 300 and float(confs[k]) >= max(a.conf, 0.55 * top_c):
                        cand_masks.append((_front_instance_key(full_mk, float(confs[k]), depth_hw, h), float(confs[k]), full_mk))
                if not cand_masks:
                    k = max(idx, key=lambda j: confs[j])
                    mk = masks[k]
                    if mk.shape != (vh, vw):
                        mk = cv2.resize(mk.astype(np.uint8), (vw, vh), interpolation=cv2.INTER_NEAREST) > 0
                    full_mk = np.zeros((h, w), bool)
                    full_mk[y0:y0 + vh, x0:x0 + vw] = mk
                    cand_masks.append((_front_instance_key(full_mk, float(confs[k]), depth_hw, h), float(confs[k]), full_mk))
                chosen_key, chosen_conf, chosen_mk = max(cand_masks, key=lambda t: t[0])
                vinfo['best_conf'] = round(chosen_conf, 3)
                # view 간 비교: 신뢰도가 0.15 이상 차이 나면 높은 신뢰도(예: center_crop 0.91 vs full 0.11)를 우선하되,
                # 둘 다 확실할 때는 더 가까운 전방 범퍼를 고른다
                view_rank = (chosen_conf >= 0.45, chosen_key, chosen_conf)
                if best_view_key is None or view_rank > best_view_key:
                    best_view_key = view_rank
                    mask = chosen_mk
                    conf = chosen_conf
                    meta['chosen_view'] = name
        meta['views'].append(vinfo)
    np.savez_compressed(a.out, mask=mask, conf=conf, meta=json.dumps(meta, ensure_ascii=False))
    print(json.dumps({'conf': conf, 'px': int(mask.sum()), **meta}, ensure_ascii=False))


if __name__ == '__main__':
    main()
