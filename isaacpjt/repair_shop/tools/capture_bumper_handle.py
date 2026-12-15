#!/usr/bin/env python3
"""범퍼 탈부착 운반 손잡이(TransportHandle_neg/pos) 장착 상태 확인용 캡처 (Isaac Sim 5.1 · headless RTX).

  ISAAC/python.sh isaacpjt/repair_shop/tools/capture_bumper_handle.py --out DIR

통합 시연과 같은 spawn_world + unified_env (sim_config.yaml) 로 장면을 열고, 픽업 거치대 위 범퍼를
사선 · 정면 · 손잡이 근접 시점에서 PNG 로 저장한다. 원본 USD 는 수정하지 않는다.
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--res', type=int, nargs=2, default=[1280, 800])
args, kit_args = ap.parse_known_args()
kit_args.append('--/app/useFabricSceneDelegate=false')

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True, 'extra_args': kit_args})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402

from spawn import load_config, spawn_world  # noqa: E402

OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)

cfg = load_config()
world = spawn_world(cfg)
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

stage = get_current_stage()
world.reset()
for _ in range(120):                      # 범퍼가 거치대에 안착하도록 0.5 s 물리
    world.step(render=False)

bcfg = (cfg.get('unified_env') or {}).get('bumper_transport') or {}
root = bcfg.get('bumper_prim', '/World/coop_bumper')
handles = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.GetName().startswith('TransportHandle_')]


def wpose(path):
    m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return np.array(m.ExtractTranslation(), float), m


rb = next((str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.GetName() == 'Front_Bumper'), root)
bc, bm = wpose(rb)
fx = np.array(bm.TransformDir(Gf.Vec3d(1, 0, 0)), float)     # 범퍼 앞면 방향 (로컬 +x)
fy = np.array(bm.TransformDir(Gf.Vec3d(0, 1, 0)), float)     # 긴 축
fx[2] = 0.0
fx /= np.linalg.norm(fx)
fy[2] = 0.0
fy /= np.linalg.norm(fy)
hp = {h.rsplit('_', 1)[-1]: wpose(h)[0] for h in handles}
top = bc + np.array([0, 0, 0.30])

views = {
    'iso_back': (top - fx * 1.6 + fy * 1.2 + np.array([0, 0, 1.1]), top, 18.0),     # 뒤(손잡이 잡는 쪽) 사선
    'iso_front': (top + fx * 1.8 - fy * 1.0 + np.array([0, 0, 0.9]), top, 18.0),
}
for side, p in hp.items():
    views[f'handle_{side}_close'] = (p - fx * 0.55 + fy * 0.35 * (1 if side == 'pos' else -1) + np.array([0, 0, 0.30]), p, 24.0)

rps = []
for vname, (eye, at, fl) in views.items():
    path = f'/World/_handle_cap_{vname}'
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(fl)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * args.res[1] / args.res[0])
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, at)), Gf.Vec3d(0, 0, 1)).GetInverse()
    xf = UsdGeom.Xformable(cam.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(m)
    rp = rep.create.render_product(path, tuple(args.res))
    ann = rep.AnnotatorRegistry.get_annotator('rgb')
    ann.attach(rp)
    rps.append((vname, rp, ann))

for _ in range(40):                       # RTX 수렴
    app.update()
saved = {}
for vname, rp, ann in rps:
    for _ in range(8):
        app.update()
    data = np.asarray(ann.get_data())
    if data.size:
        f = OUT / f'{vname}.png'
        Image.fromarray(data[:, :, :3].astype(np.uint8)).save(f)
        saved[vname] = str(f)

summary = {'handles': {k: [round(float(x), 4) for x in v] for k, v in hp.items()},
           'bumper_xyz': [round(float(x), 4) for x in bc], 'images': saved,
           'handle_cfg': bcfg.get('handles')}
(OUT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
print('[capture] ' + json.dumps(summary, ensure_ascii=False), flush=True)
app.close()
