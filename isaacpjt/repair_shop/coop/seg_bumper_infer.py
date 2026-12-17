"""seg13 YOLO 분할 모델로 한 장의 RGB 에서 지정 클래스(기본 front_bumper) 마스크를 뽑는 CLI.

Isaac 내장 Python 에는 ultralytics 가 없어서, CoopTaskRunner 가 이 스크립트를 비전 venv
(~/3rd_project_ws/envs/seg13) Python 으로 따로 실행한다 (robotics/repair_vision/synthetic/seg13_predict_api.py 와 같은 추론 규칙).

  <venv>/bin/python seg_bumper_infer.py --rgb in.png --out mask.npz [--cls front_bumper] [--weights best.pt]
출력 npz: mask (HxW bool), conf, meta(json 문자열)
"""
import argparse
import json
import os

import numpy as np

DEFAULT_W = os.path.expanduser(
    '~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rgb', required=True)
    ap.add_argument('--out', required=True)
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
    m = YOLO(a.weights)
    cid = next((i for i, n in m.names.items() if n == a.cls), None)
    if cid is None:
        raise SystemExit(f'알 수 없는 클래스 {a.cls}')
    # 카메라가 거치대(범퍼 예상 위치)를 화면 중앙에 두고 찍으므로, 전체 화면과 중앙 크롭 둘 다 추론해
    # front_bumper 신뢰도가 높은 쪽을 쓴다 (가장자리의 자기 그리퍼·다른 로봇이 분류를 흐림 · M3 오프라인 확인 0.11 → 0.91)
    views = [('full', 0, 0, w, h)]
    cw, ch = int(w * a.crop_frac), int(h * a.crop_frac)
    views.append(('center_crop', (w - cw) // 2, (h - ch) // 2, cw, ch))
    meta = {'cls': a.cls, 'weights': a.weights, 'views': []}
    mask, conf = np.zeros((h, w), bool), 0.0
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
                i = max(idx, key=lambda k: confs[k])
                vinfo['best_conf'] = round(float(confs[i]), 3)
                if float(confs[i]) > conf:
                    mk = masks[i]
                    if mk.shape != (vh, vw):
                        mk = cv2.resize(mk.astype(np.uint8), (vw, vh), interpolation=cv2.INTER_NEAREST) > 0
                    mask = np.zeros((h, w), bool)
                    mask[y0:y0 + vh, x0:x0 + vw] = mk
                    conf = float(confs[i])
                    meta['chosen_view'] = name
        meta['views'].append(vinfo)
    np.savez_compressed(a.out, mask=mask, conf=conf, meta=json.dumps(meta, ensure_ascii=False))
    print(json.dumps({'conf': conf, 'px': int(mask.sum()), **meta}, ensure_ascii=False))


if __name__ == '__main__':
    main()
