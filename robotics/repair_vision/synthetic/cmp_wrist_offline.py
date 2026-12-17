"""저장된 손목 캡처(wrist_rgb.png + wrist_capture.npz 의 GT mask)와 seg13 예측을 비교 (읽기 전용)."""
import json, os, sys, time
import cv2, numpy as np
from seg13_predict_api import predict
art, item, out = sys.argv[1], sys.argv[2], sys.argv[3]
os.makedirs(out, exist_ok=True)
rgb = cv2.imread(art + '/wrist_rgb.png')[..., ::-1].copy(); gt = np.load(art + '/wrist_capture.npz')['mask']
t = time.time(); pm, c, meta = predict(rgb, item, conf=0.05); ms = (time.time() - t) * 1000
iou = (pm & gt).sum() / max((pm | gt).sum(), 1)
edge = lambda m: m.astype(np.uint8) - cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8))
r = {'item': item, 'gt_px': int(gt.sum()), 'pred_px': int(pm.sum()), 'conf': round(c, 3), 'iou': round(float(iou), 3), 'ms': round(ms), 'n_cand': meta['n_candidates']}
if pm.any() and gt.any():
    dt = cv2.distanceTransform((1 - edge(gt)).astype(np.uint8), cv2.DIST_L2, 3); dp = cv2.distanceTransform((1 - edge(pm)).astype(np.uint8), cv2.DIST_L2, 3)
    e1, e2 = dt[edge(pm) > 0], dp[edge(gt) > 0]
    r.update({'edge_pred_to_gt_mean_px': round(float(e1.mean()), 2), 'edge_gt_to_pred_mean_px': round(float(e2.mean()), 2), 'edge_max_px': round(float(max(e1.max(), e2.max())), 1)})
print(json.dumps(r, ensure_ascii=False))
json.dump(r, open(out + '/result.json', 'w'), ensure_ascii=False, indent=1)
vis = rgb[..., ::-1].copy(); ov = vis.copy(); ov[gt] = (0, 255, 0); ov[pm] = (0, 0, 255); ov[gt & pm] = (0, 255, 255)
o = cv2.addWeighted(vis, .45, ov, .55, 0); cv2.imwrite(out + '/overlay.png', o)
ys, xs = np.where(gt | pm)
if len(ys):
    y0, y1, x0, x1 = max(ys.min() - 30, 0), min(ys.max() + 30, o.shape[0]), max(xs.min() - 30, 0), min(xs.max() + 30, o.shape[1])
    cv2.imwrite(out + '/crop_x4.png', cv2.resize(o[y0:y1, x0:x1], None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))
