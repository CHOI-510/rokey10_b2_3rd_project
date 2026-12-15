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
ap.add_argument('--box-size', type=float, nargs=3, default=[0.26, 0.34, 0.30], help='박스 x(차체 앞뒤) y(좌우) z(높이) m · 흡착 홈(깊이 0.28 x 폭 0.72)에 두 개')
ap.add_argument('--sweep-j1', action='store_true', help='물체를 넣은 로봇(robot1·robot3)의 j1 을 홈 자세로 360° 돌려 물체가 밀리는지 측정')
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
BOX_SIZE = tuple(args.box_size)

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
slots_by_robot = {n: (robots[n].get('base_tray_slots') or {}) for n in SHOW}
if args.with_items:
    for name in SHOW:
        slots = robots[name].get('base_tray_slots') or {}
        if 'toolbox_A' in slots:
            # 공구상자 긴 변(로컬 x 0.32)이 홈 긴 변(차체 앞뒤 x)과 같음 → 슬롯 yaw 그대로
            placed[f'{name}_toolbox_A'] = add_dynamic(f'/World/items/{name}_tray_toolbox_A', slots['toolbox_A'], 'toolbox_A', 0.0)
            placed[f'{name}_toolbox_B'] = add_dynamic(f'/World/items/{name}_tray_toolbox_B', slots['toolbox_B'], 'toolbox_B', 0.0)
        if 'boxes' in slots:
            sp, sm = wpose(slots['boxes'])
            fy = np.array(sm.TransformDir(Gf.Vec3d(0, 1, 0)), float)
            for i, off in enumerate((-0.18, 0.18)):              # 홈 폭 0.72 안에 0.34 두 개 (간격 2 cm)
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

sweep = {}
if args.sweep_j1:
    from isaacsim.core.experimental.prims import Articulation
    from pxr import UsdPhysics as _UP
    for rn in [n for n in SHOW if any(k.startswith(rn_ + '_') for rn_ in [n] for k in placed)]:
        rp_ = robots[rn]['prim']
        root_ = next(p for p in Usd.PrimRange(stage.GetPrimAtPath(rp_)) if p.HasAPI(_UP.ArticulationRootAPI))
        art = Articulation(str(root_.GetPath()))
        nm = list(art.dof_names)
        pre = 'ur_' if 'ur_shoulder_pan_joint' in nm else ''
        ix = [nm.index(pre + n) for n in ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                                           'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')]
        home = np.deg2rad([0, -95, 130, 55, 90, 0])
        q = art.get_dof_positions().numpy().copy()
        q[0, ix] = home
        art.set_dof_positions(q)
        art.set_dof_position_targets(q)
        for _ in range(480):
            world.step(render=False)
        items_ = {k: p for k, p in placed.items() if k.startswith(rn + '_')}
        def rel_pos(path):                           # 차체 좌표계 기준 위치 (AMR 자체가 밀린 것은 제외)
            cp, cm = wpose(f'{rp_}/chassis_link')
            return np.array(cm.GetInverse().Transform(Gf.Vec3d(*map(float, wpose(path)[0]))), float)
        before = {k: rel_pos(p) for k, p in items_.items()}
        c0 = wpose(f'{rp_}/chassis_link')[0].copy()
        worst = {k: 0.0 for k in items_}
        comp = {k: [0.0, 0.0, 0.0] for k in items_}     # 차체 기준 |dx| |dy| |dz| 최대 (x 앞뒤 · y 좌우 · z 위아래)
        drift = 0.0
        # 팔 링크 메시 점 (j1 회전 중 어깨·상완·전완 · 매 스텝 월드로 변환) 과 물체 방향상자 사이 최단 거리
        arm_meshes = []
        for ln in ('ur_base_link_inertia', 'ur_shoulder_link', 'ur_upper_arm_link', 'ur_forearm_link'):
            for pr in Usd.PrimRange(stage.GetPrimAtPath(f'{rp_}/{ln}'), Usd.TraverseInstanceProxies()):
                if pr.IsA(UsdGeom.Mesh):
                    P_ = UsdGeom.Mesh(pr).GetPointsAttr().Get()
                    if P_:
                        arm_meshes.append((pr, np.array([[*q, 1.0] for q in P_], float)))
        box_def = {}
        for k, p in items_.items():
            if 'toolbox' in k:
                box_def[k] = (np.array([0.0, 0.0, 0.125]), np.array([0.16, 0.0725, 0.125]))
            else:
                box_def[k] = (np.zeros(3), np.array(BOX_SIZE) / 2.0)
        clear = {k: [9.9, None] for k in items_}
        tilt = {k: 0.0 for k in items_}
        slot_of = {k: (slots_by_robot[rn].get('toolbox_A' if k.endswith('toolbox_A') else 'toolbox_B' if k.endswith('toolbox_B') else 'boxes')) for k in items_}

        def arm_world_pts():
            return np.vstack([pts_h @ np.array(UsdGeom.Xformable(pr).ComputeLocalToWorldTransform(Usd.TimeCode.Default()), float)
                              for pr, pts_h in arm_meshes])[:, :3]
        for a_ in np.deg2rad(np.linspace(0.0, 360.0, 181)):          # 2° 간격 · 각 2° 마다 0.1 s 물리
            tgt = art.get_dof_positions().numpy().copy()
            tgt[0, ix[0]] = a_
            art.set_dof_position_targets(tgt)
            for _ in range(24):
                world.step(render=False)
            drift = max(drift, float(np.linalg.norm(wpose(f'{rp_}/chassis_link')[0] - c0)))
            apts = arm_world_pts()
            for k, p in items_.items():
                ip, im = wpose(p)
                R_ = np.array(im.RemoveScaleShear().ExtractRotationMatrix(), float)   # 박스 prim 은 크기 스케일이 있어 정규화
                loc = (apts - ip) @ R_.T
                c_, h_ = box_def[k]
                dd = np.abs(loc - c_) - h_
                sd = np.linalg.norm(np.maximum(dd, 0.0), axis=1) + np.minimum(dd.max(axis=1), 0.0)
                up = R_[2]                                                 # 물체 위쪽 축(월드)
                cz = np.array(wpose(f'{rp_}/chassis_link')[1].RemoveScaleShear().ExtractRotationMatrix(), float)[2]
                tilt[k] = max(tilt[k], float(np.rad2deg(np.arccos(np.clip(float(up @ cz), -1.0, 1.0)))))
                m_ = float(sd.min())
                if m_ < clear[k][0]:
                    clear[k] = [m_, round(float(np.rad2deg(a_)), 1)]
            for k, p in items_.items():
                dv = rel_pos(p) - before[k]
                worst[k] = max(worst[k], float(np.linalg.norm(dv)))
                comp[k] = [max(comp[k][i], abs(float(dv[i]))) for i in range(3)]
        final_in = {}
        for k, p in items_.items():
            rl = rel_pos(p)
            sp_ = np.array(wpose(slot_of[k])[1].GetInverse().Transform(Gf.Vec3d(*map(float, wpose(p)[0]))), float)
            hx, hy = (0.17, 0.09) if 'toolbox' in k else (0.15, 0.20)
            final_in[k] = abs(sp_[0]) <= hx and abs(sp_[1]) <= hy
        sweep[rn] = {'j1_swept_deg': 360, 'home_pose_deg': [0, -95, 130, 55, 90, 0],
                     'item_max_displacement_vs_chassis_m': {k: round(v, 4) for k, v in worst.items()},
                     'item_max_abs_dxyz_vs_chassis_m': {k: [round(x, 4) for x in v] for k, v in comp.items()},
                     'item_max_tilt_deg': {k: round(v, 1) for k, v in tilt.items()},
                     'item_final_in_slot': {k: bool(final_in[k]) for k in items_},
                     'min_clearance_arm_to_item_m': {k: [round(v[0], 4), v[1]] for k, v in clear.items()},
                     'chassis_max_drift_m': round(drift, 4)}
        # 다음 시험·촬영을 위해 j1 원위치
        tgt = art.get_dof_positions().numpy().copy()
        tgt[0, ix[0]] = 0.0
        art.set_dof_position_targets(tgt)
        for _ in range(240):
            world.step(render=False)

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

from pxr import UsdShade as _US  # noqa: E402
rubber = {}
for n in SHOW:
    bp = stage.GetPrimAtPath(f'{robots[n]["prim"]}/mid_mount/arm_pedestal/block')
    bm = _US.MaterialBindingAPI(bp).ComputeBoundMaterial('physics')[0] if bp.IsValid() else None
    pp = stage.GetPrimAtPath(str(bm.GetPath())) if bm else None
    rubber[n] = {'bound_material': str(bm.GetPath()) if bm else None,
                 'mu_static': pp.GetAttribute('physics:staticFriction').Get() if pp else None,
                 'mu_dynamic': pp.GetAttribute('physics:dynamicFriction').Get() if pp else None}
summary = {
    'tag': tag,
    'rubber_surface': rubber,
    'images': saved,
    'settle_after_s': args.settle_s if args.with_items else None,
    'settle': settle,
    'j1_sweep': sweep,
    'robots': {n: {'hardware': robots[n].get('hardware', 'gripper'),
                   'tray_slots': robots[n].get('base_tray_slots')} for n in SHOW},
}
(OUT / f'summary_{tag}.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
print('[capture] ' + json.dumps(summary, ensure_ascii=False), flush=True)
app.close()
