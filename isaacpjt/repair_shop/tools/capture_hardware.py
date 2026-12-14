#!/usr/bin/env python3
"""일체형 페데스탈 + 트레이 홈 하드웨어 확인용 캡처 (Isaac Sim 5.1 · headless RTX).

  ISAAC/python.sh capture_hardware.py --out DIR                 # 기본 사진 (빈 트레이)
  ISAAC/python.sh capture_hardware.py --out DIR --with-items    # 홈에 공구상자 A·B / 박스 2개를 넣고 물리로 안착시킨 뒤 촬영

통합 시연과 같은 spawn_world + unified_env (sim_config.yaml) 로 장면을 연다. 원본 USD 는 수정하지 않는다.
투핑거 대표 = robot1 · 흡착 대표 = robot3. 카메라 2개(측후방 사선 · 위)씩 PNG 저장 + 안착 측정 JSON.
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--with-items', action='store_true')
ap.add_argument('--settle-s', type=float, default=2.0, help='물체 안착 물리 시간 (sim s)')
ap.add_argument('--res', type=int, nargs=2, default=[1280, 800])
args, kit_args = ap.parse_known_args()
kit_args.append('--/app/useFabricSceneDelegate=false')

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True, 'extra_args': kit_args})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from spawn import load_config, spawn_world  # noqa: E402

OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
TOOLBOX_DIR = SHOP / 'assets' / 'toolbox'
BOX_SIZE = (0.45, 0.35, 0.30)            # PartsRack/Box_* 와 같은 크기 (홈 안에서 0.45 = 차체 앞뒤 x)

cfg = load_config()
world = spawn_world(cfg)
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

stage = get_current_stage()
robots = {r['name']: r for r in cfg['robots']}
SHOW = [n for n in ('robot1', 'robot3') if n in robots]


def wpose(path):
    m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return np.array(m.ExtractTranslation(), float), m


def chassis_frame(name):
    p, m = wpose(f'{robots[name]["prim"]}/chassis_link')
    fx = np.array(m.TransformDir(Gf.Vec3d(1, 0, 0)), float)
    return p, math.atan2(fx[1], fx[0])


def add_dynamic(path, slot_path, kind, yaw_extra=0.0):
    """홈 슬롯 기준 위치(홈 바닥 중앙) 위 1 cm 에 동역학 물체 생성. kind = toolbox_A | toolbox_B | box."""
    sp, sm = wpose(slot_path)
    fx = np.array(sm.TransformDir(Gf.Vec3d(1, 0, 0)), float)
    yaw = math.degrees(math.atan2(fx[1], fx[0])) + yaw_extra
    if kind.startswith('toolbox'):
        prim = UsdGeom.Xform.Define(stage, path).GetPrim()
        prim.GetReferences().AddReference(str(TOOLBOX_DIR / f'Toolbox_{kind[-1]}_Gripper.usda'))
        z = sp[2] + 0.01
    else:
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(0.80, 0.58, 0.36)])
        prim = cube.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(3.0)
        z = sp[2] + 0.01 + BOX_SIZE[2] / 2
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(float(sp[0]), float(sp[1]), float(z)))
    xf.AddRotateZOp().Set(float(yaw))
    if kind == 'box':
        xf.AddScaleOp().Set(Gf.Vec3f(*BOX_SIZE))
    return path


placed = {}
if args.with_items:
    for name in SHOW:
        slots = robots[name].get('base_tray_slots') or {}
        if 'toolbox_A' in slots:
            # 공구상자 긴 변(로컬 x 0.32)을 홈 긴 변(차체 y)에 맞춤 → 슬롯 yaw + 90°
            placed[f'{name}_toolbox_A'] = add_dynamic(f'/World/items/{name}_tray_toolbox_A', slots['toolbox_A'], 'toolbox_A', 90.0)
            placed[f'{name}_toolbox_B'] = add_dynamic(f'/World/items/{name}_tray_toolbox_B', slots['toolbox_B'], 'toolbox_B', 90.0)
        if 'boxes' in slots:
            sp, sm = wpose(slots['boxes'])
            fy = np.array(sm.TransformDir(Gf.Vec3d(0, 1, 0)), float)
            for i, off in enumerate((-0.18, 0.18)):              # 홈 폭 0.72 안에 0.35 두 개 (간격 1 cm)
                path = add_dynamic(f'/World/items/{name}_tray_box_{i}', slots['boxes'], 'box')
                xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
                t = xf.GetOrderedXformOps()[0]
                v = np.array(t.Get(), float) + fy * off
                t.Set(Gf.Vec3d(*map(float, v)))
                placed[f'{name}_box_{i}'] = path

world.reset()
init = {k: wpose(p)[0] for k, p in placed.items()}
init_rel = {}
for k, p in placed.items():
    rname = k.split('_')[0]
    init_rel[k] = init[k] - chassis_frame(rname)[0]
steps = int(args.settle_s * 240) if args.with_items else 60
for _ in range(steps):
    world.step(render=False)

settle = {}
for k, p in placed.items():
    rname = k.split('_')[0]
    rel = wpose(p)[0] - chassis_frame(rname)[0]
    settle[k] = {'prim': p, 'drop_m': round(float(init_rel[k][2] - rel[2]), 4),
                 'xy_shift_m': round(float(np.linalg.norm((rel - init_rel[k])[:2])), 4),
                 'final_z_world_m': round(float(wpose(p)[0][2]), 4)}

# 카메라: 투핑거 robot1 / 흡착 robot3 각각 측후방 사선 + 위
rps = []
views = {}
for name in SHOW:
    c, yaw = chassis_frame(name)
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    left = np.array([-fwd[1], fwd[0], 0.0])
    tray_c = c + fwd * (-0.15)
    views[f'{name}_iso'] = (tray_c + left * 1.55 - fwd * 1.25 + np.array([0, 0, 1.55]), tray_c + np.array([0, 0, 0.55]), 18.0, None)
    views[f'{name}_top'] = (tray_c + np.array([0, 0, 2.9]), tray_c + np.array([0, 0, 0.3]), 22.0, fwd)
for vname, (eye, at, fl, up) in views.items():
    path = f'/World/_hw_cap_{vname}'
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(fl)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * args.res[1] / args.res[0])
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
    upv = Gf.Vec3d(*map(float, up)) if up is not None else Gf.Vec3d(0, 0, 1)
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, at)), upv).GetInverse()
    xf = UsdGeom.Xformable(cam.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(m)
    rp = rep.create.render_product(path, tuple(args.res))
    ann = rep.AnnotatorRegistry.get_annotator('rgb')
    ann.attach(rp)
    rps.append((vname, rp, ann))

for _ in range(40):                       # RTX 수렴
    app.update()
tag = 'items' if args.with_items else 'base'
saved = {}
for vname, rp, ann in rps:
    for _ in range(8):
        app.update()
    data = np.asarray(ann.get_data())
    if data.size:
        f = OUT / f'{vname}_{tag}.png'
        Image.fromarray(data[:, :, :3].astype(np.uint8)).save(f)
        saved[vname] = str(f)

summary = {
    'tag': tag,
    'images': saved,
    'settle_after_s': args.settle_s if args.with_items else None,
    'settle': settle,
    'robots': {n: {'hardware': robots[n].get('hardware', 'gripper'),
                   'tray_slots': robots[n].get('base_tray_slots')} for n in SHOW},
}
(OUT / f'summary_{tag}.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
print('[capture] ' + json.dumps(summary, ensure_ascii=False), flush=True)
app.close()
