#!/usr/bin/env python3
"""Isaac Sim 5.1 Replicator 로 13종 공구·부품 RGB + instance mask 생성 (원본 마스크 보존).

  env -u PYTHONPATH -u AMENT_PREFIX_PATH $ISAAC/python.sh gen_seg13.py \
      --assets ~/3rd_project_ws/data/seg13/src/asset --out <run_dir>/raw --scenes 8 --views 3 --seed 0

장면 = 무작위 배치 1개, 장면당 여러 시점. 장면 종류(group):
  tool_wrist : 작업대 위 공구 1~4개 · 손목 D455 비슷한 위에서 내려다본 근거리 시점 (0.25~0.75 m)
  part_large : 바닥 위 큰 부품 1~3개 · 1.2~4 m 거리 사람/모바일 높이 시점
  mixed      : 큰 부품 옆 바닥/작업대에 공구 · 중간 거리
출력 (frame 마다):
  rgb/<fid>.png             원본 RGB (무손실)
  mask/<fid>.png            uint16 instance id (0 = 배경) · instance_segmentation 원본 id 를 그대로 다시 번호만 매김
  meta/<fid>.json           id → {class, prim, raw_id, pixels} · 카메라 · 장면 정보
폐부품 더미 · 장비(리프트·지게차·차량·스크랩) asset 은 쓰지 않는다. 배경은 단색/거칠기 무작위 판·상자 · 무표시 방해물(기본 도형).
"""
import argparse
import json
import math
import os
import random
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument('--assets', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--scenes', type=int, default=8)
ap.add_argument('--views', type=int, default=3)
ap.add_argument('--seed', type=int, default=0)
ap.add_argument('--start-scene', type=int, default=0)
ap.add_argument('--width', type=int, default=1280)
ap.add_argument('--height', type=int, default=720)
ap.add_argument('--subframes', type=int, default=4)
ap.add_argument('--group-weights', default='tool_wrist:0.35,part_large:0.45,mixed:0.20')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True, 'renderer': 'RaytracedLighting', 'width': args.width, 'height': args.height})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade  # noqa: E402
from isaacsim.core.utils.semantics import add_labels  # noqa: E402

TOOLS = ['spanner', 'socket_wrench', 'drill', 'bulb']
PARTS = ['front_bumper', 'rear_bumper', 'rear_left_tire', 'rear_left_rim', 'hood', 'front_left_door',
         'engine_cover', 'right_engine_rail', 'radiator_core']
CLASSES = TOOLS + PARTS
# 파일 · 실제 최대 길이(m, 대략 실차/실공구 치수) · 최대 복제 수
SPEC = {
    'spanner': ('spanner_Wrench.usda', 0.33, 2),
    'socket_wrench': ('socket_wrench.usda', 0.16, 2),   # 원본 그대로 0.16 m
    'drill': ('drill.usda', 0.24, 2),                   # 원본 5.5 m → 실제 드릴 크기
    'bulb': ('Ampoule_usd/Ampoule.usd', 0.10, 2),
    'front_bumper': ('Front_Bumper.usd', None, 1),
    'rear_bumper': ('Rear_Bumper.usd', None, 1),
    'rear_left_tire': ('Rear_Left_Tire.usd', None, 1),
    'rear_left_rim': ('Rear_Left_Rim.usd', None, 1),
    'hood': ('Hood.usd', None, 1),
    'front_left_door': ('Front_Left_Door.usd', None, 1),
    'engine_cover': ('EnginCover.usd', None, 1),
    'right_engine_rail': ('EngineRail_R.usd', None, 1),
    'radiator_core': ('RadiatorCore_V3.usd', None, 1),
}
# asset 안에 섞인 다른 부품 메시 (원본 파일은 그대로 · 이 장면에서만 숨김)
STRAY = {'engine_cover': ['/Greenhouse_V3_8_3']}   # 차량 유리(Glass) 조각 · 커버에서 0.6 m 떨어져 있음
rng = random.Random(args.seed)
for d in ('rgb', 'mask', 'meta'):
    os.makedirs(os.path.join(args.out, d), exist_ok=True)

ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.Xform.Define(stage, '/World')


def mat(path, color, rough=0.6, metal=0.0):
    m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + '/S')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metal)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return m, sh


def box(path, size, pos, material):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(material)
    return c


# 배경: 바닥 · 벽 2면 · 작업대 · 방해물 (모두 semantic 없음 = 배경)
floor_m, floor_s = mat('/World/Looks/floor', (0.5, 0.5, 0.5))
wall_m, wall_s = mat('/World/Looks/wall', (0.7, 0.7, 0.7))
table_m, table_s = mat('/World/Looks/table', (0.4, 0.3, 0.2))
dis_m, dis_s = mat('/World/Looks/dis', (0.3, 0.3, 0.6))
box('/World/bg/floor', (40, 40, 0.02), (0, 0, -0.01), floor_m)
box('/World/bg/wall_a', (40, 0.1, 8), (0, 9, 4), wall_m)
box('/World/bg/wall_b', (0.1, 40, 8), (-9, 0, 4), wall_m)
TABLE_H = 0.75
table = box('/World/bg/table', (1.2, 0.8, TABLE_H), (0, 0, TABLE_H / 2), table_m)
dis = []
for i in range(4):
    shape = (UsdGeom.Cylinder if i % 2 else UsdGeom.Cube).Define(stage, f'/World/bg/dis{i}')
    UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(dis_m)
    dis.append(shape)

seg_m, _ = mat('/World/Looks/seg_opaque', (0.5, 0.5, 0.5), 0.9)   # 마스크 패스용 불투명 재질 (유리도 마스크에 포함)
dome = UsdLux.DomeLight.Define(stage, '/World/light/dome')
sun = UsdLux.DistantLight.Define(stage, '/World/light/sun')
rect = UsdLux.SphereLight.Define(stage, '/World/light/lamp')

bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])


def set_xf(prim, pos=(0, 0, 0), quat=None, scale=None, pre_rot=None):
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    x.AddOrientOp().Set(quat or Gf.Quatf(1, 0, 0, 0))
    if scale is not None:
        x.AddScaleOp().Set(Gf.Vec3f(scale, scale, scale))


# 자동차 부품의 material:binding 은 팀 장면 경로(/World/Sonata_Maintenance_V5/Looks/*)를 가리켜 reference 밖이라 무시된다.
# → 팀 장면의 Looks 만 reference 하고 같은 이름 material 로 다시 bind (원본 asset 파일은 수정하지 않음)
SONATA = os.path.join(args.assets, 'Sonata_Maintenance_V5.usda')
looks = stage.DefinePrim('/World/SonataLooks')
looks.GetReferences().AddReference(SONATA, '/Sonata/Looks')
SONATA_PREFIX = '/World/Sonata_Maintenance_V5/Looks/'
paint_inputs = []


def rebind_sonata(asset_prim, fpath):
    layer = Sdf.Layer.FindOrOpen(fpath)
    dp = '/' + layer.defaultPrim
    n = 0

    def visit(path):
        nonlocal n
        if path.IsPropertyPath() and path.name == 'material:binding':
            for t in layer.GetRelationshipAtPath(path).targetPathList.GetAddedOrExplicitItems():
                t = str(t)
                if t.startswith(SONATA_PREFIX):
                    rel = str(path.GetPrimPath())[len(dp):]
                    prim = stage.GetPrimAtPath(asset_prim.GetPath().pathString + rel)
                    m = UsdShade.Material(stage.GetPrimAtPath('/World/SonataLooks/' + t[len(SONATA_PREFIX):]))
                    if prim and m:
                        UsdShade.MaterialBindingAPI.Apply(prim).Bind(m, UsdShade.Tokens.strongerThanDescendants)
                        n += 1
    layer.Traverse(Sdf.Path('/'), visit)
    return n


# 물체: /World/obj/<cls>_<k>(위치·자세) / norm(축·크기·중심 정규화) / asset(reference)
objects = {}
for cls, (fname, target, copies) in SPEC.items():
    for k in range(copies):
        root = f'/World/obj/{cls}_{k}'
        rp = UsdGeom.Xform.Define(stage, root).GetPrim()
        norm = UsdGeom.Xform.Define(stage, root + '/norm').GetPrim()
        a = stage.DefinePrim(root + '/norm/asset')
        a.GetReferences().AddReference(os.path.join(args.assets, fname))
        sub = Usd.Stage.Open(os.path.join(args.assets, fname), Usd.Stage.LoadNone)
        upy = UsdGeom.GetStageUpAxis(sub) == UsdGeom.Tokens.y
        # Y-up asset → Z-up
        ax = UsdGeom.Xformable(a)
        ax.ClearXformOpOrder()
        ax.AddOrientOp().Set(Gf.Quatf(math.cos(math.pi / 4), math.sin(math.pi / 4), 0, 0) if upy else Gf.Quatf(1, 0, 0, 0))
        for stray in STRAY.get(cls, []):
            sp = stage.GetPrimAtPath(a.GetPath().pathString + stray)
            if sp:
                UsdGeom.Imageable(sp).MakeInvisible()
                print(f'[gen] {cls}: asset 에 섞인 다른 부품 메시 숨김 {stray}', flush=True)
        bbc.Clear()
        r = bbc.ComputeRelativeBound(a, rp).ComputeAlignedRange()
        size = r.GetSize()
        s = 1.0 if target is None else target / max(size)
        c = (r.GetMin() + r.GetMax()) / 2
        nx = UsdGeom.Xformable(norm)
        nx.ClearXformOpOrder()
        nx.AddScaleOp().Set(Gf.Vec3f(s, s, s))
        nx.AddTranslateOp().Set(Gf.Vec3d(-c[0], -c[1], -c[2]))
        nb = rebind_sonata(a, os.path.join(args.assets, fname)) if target is None else 0
        add_labels(rp, labels=[cls], instance_name='class')
        UsdGeom.Imageable(rp).MakeInvisible()
        set_xf(rp, (0, 0, -50))
        objects.setdefault(cls, []).append(rp)
        print(f'[gen] {cls}_{k}: raw max {max(size):.4f} → scale {s:.4f} (target {target} m, upY={upy}, rebind {nb})', flush=True)


def q_from_euler(rx, ry, rz):
    q = (Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(rz)) * Gf.Rotation(Gf.Vec3d(0, 1, 0), math.degrees(ry)) *
         Gf.Rotation(Gf.Vec3d(1, 0, 0), math.degrees(rx))).GetQuat()
    return Gf.Quatf(q.GetReal(), *[float(v) for v in q.GetImaginary()])


def place(prim, x, y, surface_z, rest):
    """rest=(rx,ry) 자세 + 무작위 yaw · 바닥면이 surface_z 에 닿도록. 반환 (xy 반경, 높이)."""
    yaw = rng.uniform(-math.pi, math.pi)
    q = q_from_euler(rest[0], rest[1], yaw)
    set_xf(prim, (x, y, 0), q)
    bbc.Clear()
    r = bbc.ComputeWorldBound(prim).ComputeAlignedRange()
    dz = surface_z - r.GetMin()[2] + 0.001
    set_xf(prim, (x, y, dz), q)
    sz = r.GetSize()
    return 0.5 * math.hypot(sz[0], sz[1]), sz[2]


TOOL_RESTS = [(0, 0), (0, 0), (0, 0), (math.pi, 0), (math.pi / 2, 0), (0, math.pi / 2)]
PART_RESTS = [(0, 0), (0, 0), (math.pi / 2, 0), (-math.pi / 2, 0), (0, math.pi / 2), (math.pi, 0)]


def rand_color(lo=0.05, hi=0.95):
    return Gf.Vec3f(*[rng.uniform(lo, hi) for _ in range(3)])


def randomize_env(group):
    floor_s.GetInput('diffuseColor').Set(rand_color(0.1, 0.8))
    floor_s.GetInput('roughness').Set(rng.uniform(0.2, 0.95))
    wall_s.GetInput('diffuseColor').Set(rand_color(0.2, 0.95))
    table_s.GetInput('diffuseColor').Set(rand_color(0.05, 0.9))
    table_s.GetInput('roughness').Set(rng.uniform(0.2, 0.9))
    table_s.GetInput('metallic').Set(rng.choice([0.0, 0.0, 0.6]))
    dis_s.GetInput('diffuseColor').Set(rand_color())
    dome.CreateIntensityAttr().Set(rng.uniform(300, 1500))
    dome.CreateColorAttr().Set(Gf.Vec3f(1, rng.uniform(0.85, 1), rng.uniform(0.7, 1)))
    sun.CreateIntensityAttr().Set(rng.uniform(500, 3500))
    sun.CreateAngleAttr().Set(rng.uniform(0.5, 5))
    set_xf(sun.GetPrim(), (0, 0, 10), q_from_euler(rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8), rng.uniform(-3, 3)))
    rect.CreateIntensityAttr().Set(rng.choice([0, rng.uniform(2e4, 1.5e5)]))
    rect.CreateRadiusAttr().Set(0.15)
    set_xf(rect.GetPrim(), (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(1.5, 3)))


def scatter(clss, area, surface_z, rests, existing=None):
    """원 겹침 피하며 배치 · 실패하면 그 물체 생략. 반환 [(cls, prim, center, top)]."""
    placed = list(existing or [])
    out = []
    used = {}
    for cls in clss:
        k = used.get(cls, 0)
        if k >= len(objects[cls]):
            continue
        prim = objects[cls][k]
        UsdGeom.Imageable(prim).MakeVisible()
        for _ in range(30):
            x, y = rng.uniform(*area[0]), rng.uniform(*area[1])
            rad, h = place(prim, x, y, surface_z, rng.choice(rests))
            if all(math.hypot(x - px, y - py) > (rad + pr) * 0.85 for px, py, pr in placed):
                placed.append((x, y, rad))
                out.append((cls, prim, (x, y, surface_z + h / 2), h, rad))
                used[cls] = k + 1
                break
        else:
            UsdGeom.Imageable(prim).MakeInvisible()
            set_xf(prim, (0, 0, -50))
    return out


def place_distractors(area, surface_z, n, objs=()):
    for i, d in enumerate(dis):
        if i < n:
            UsdGeom.Imageable(d).MakeVisible()
            s = rng.uniform(0.03, 0.25) if surface_z > 0.1 else rng.uniform(0.1, 0.6)
            for _ in range(30):
                px, py = rng.uniform(*area[0]), rng.uniform(*area[1])
                if all(math.hypot(px - o[2][0], py - o[2][1]) > o[4] + s for o in objs):
                    break
            else:
                UsdGeom.Imageable(d).MakeInvisible()
                continue
            x = UsdGeom.Xformable(d)
            x.ClearXformOpOrder()
            x.AddTranslateOp().Set(Gf.Vec3d(px, py, surface_z + s / 2))
            x.AddScaleOp().Set(Gf.Vec3f(s * rng.uniform(0.5, 1.5), s * rng.uniform(0.5, 1.5), s / 2 if isinstance(d, UsdGeom.Cylinder) else s))
        else:
            UsdGeom.Imageable(d).MakeInvisible()


# 클래스 순환 덱 (모든 클래스 고르게)
decks = {'tool': [], 'part': []}


def draw(kind, n):
    out = []
    for _ in range(n):
        if not decks[kind]:
            decks[kind] = (TOOLS if kind == 'tool' else PARTS)[:]
            rng.shuffle(decks[kind])
        out.append(decks[kind].pop())
    return out


def hide_all():
    for prims in objects.values():
        for p in prims:
            UsdGeom.Imageable(p).MakeInvisible()
            set_xf(p, (0, 0, -50))


def build_scene(group):
    hide_all()
    randomize_env(group)
    if group == 'tool_wrist':
        UsdGeom.Imageable(table).MakeVisible()
        tw, td = rng.uniform(0.9, 1.6), rng.uniform(0.6, 1.0)
        x = UsdGeom.Xformable(table)
        x.ClearXformOpOrder()
        x.AddTranslateOp().Set(Gf.Vec3d(0, 0, TABLE_H / 2))
        x.AddScaleOp().Set(Gf.Vec3f(tw, td, TABLE_H))
        area = ((-tw / 2 + 0.12, tw / 2 - 0.12), (-td / 2 + 0.1, td / 2 - 0.1))
        objs = scatter(draw('tool', rng.randint(1, 4)), ((-0.25, 0.25), (-0.2, 0.2)), TABLE_H, TOOL_RESTS)
        place_distractors(((-0.35, 0.35), (-0.25, 0.25)), TABLE_H, rng.randint(0, 2), objs)
    elif group == 'part_large':
        UsdGeom.Imageable(table).MakeInvisible()
        objs = scatter(draw('part', rng.randint(1, 3)), ((-1.4, 1.4), (-1.4, 1.4)), 0.0, PART_RESTS)
        place_distractors(((-2.5, 2.5), (-2.5, 2.5)), 0.0, rng.randint(0, 3), objs)
    else:
        UsdGeom.Imageable(table).MakeInvisible()
        objs = scatter(draw('part', rng.randint(1, 2)), ((-1.0, 1.0), (-1.0, 1.0)), 0.0, PART_RESTS)
        objs += scatter(draw('tool', rng.randint(1, 3)), ((-1.0, 1.0), (-1.0, 1.0)), 0.0, TOOL_RESTS,
                        existing=[(o[2][0], o[2][1], o[4]) for o in objs])
        place_distractors(((-2, 2), (-2, 2)), 0.0, rng.randint(0, 2), objs)
    return objs


def camera_pose(group, objs):
    tgt = objs[rng.randrange(len(objs))][2] if objs else (0, 0, TABLE_H)
    if group == 'tool_wrist':
        at = np.array([tgt[0] + rng.uniform(-0.06, 0.06), tgt[1] + rng.uniform(-0.06, 0.06), TABLE_H])
        dist = rng.uniform(0.25, 0.75)
        tilt = math.radians(rng.uniform(0, 40))
        az = rng.uniform(-math.pi, math.pi)
        focal = rng.uniform(13, 18)   # D455 컬러 HFOV ~90° 근방
    else:
        at = np.array(tgt) + np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2), 0])
        dist = rng.uniform(1.2, 4.0) if group == 'part_large' else rng.uniform(0.8, 2.2)
        tilt = math.radians(rng.uniform(25, 75))
        az = rng.uniform(-math.pi, math.pi)
        focal = rng.uniform(14, 28)
    eye = at + dist * np.array([math.sin(tilt) * math.cos(az), math.sin(tilt) * math.sin(az), math.cos(tilt)])
    eye[2] = max(eye[2], 0.25)
    return eye, at, focal


GROUPS = []
for item in args.group_weights.split(','):
    g, w = item.split(':')
    GROUPS.append((g, float(w)))

cam_path = '/World/cam'
cam_geom = UsdGeom.Camera.Define(stage, cam_path)
cam_geom.CreateClippingRangeAttr(Gf.Vec2f(0.01, 200.0))
rp_ = rep.create.render_product(cam_path, (args.width, args.height))
rgb_ann = rep.AnnotatorRegistry.get_annotator('rgb')
inst_ann = rep.AnnotatorRegistry.get_annotator('instance_segmentation', init_params={'colorize': False, 'semanticTypes': ['class']})
rgb_ann.attach(rp_)
inst_ann.attach(rp_)
rep.orchestrator.set_capture_on_play(False)


def set_seg_override(on):
    for prims in objects.values():
        for p in prims:
            api = UsdShade.MaterialBindingAPI.Apply(p)
            if on:
                api.Bind(seg_m, UsdShade.Tokens.strongerThanDescendants)
            else:
                api.UnbindDirectBinding()


def set_camera(eye, at, focal):
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*at), Gf.Vec3d(0, 0, 1)).GetInverse()
    x = UsdGeom.Xformable(cam_geom.GetPrim())
    x.ClearXformOpOrder()
    x.AddTransformOp().Set(m)
    cam_geom.GetFocalLengthAttr().Set(focal)
    cam_geom.GetHorizontalApertureAttr().Set(20.955)
    cam_geom.GetVerticalApertureAttr().Set(20.955 * args.height / args.width)


for _ in range(10):
    app.update()

t0 = time.time()
n_frames = 0
stats = {c: 0 for c in CLASSES}
for si in range(args.start_scene, args.start_scene + args.scenes):
    r = rng.random() * sum(w for _, w in GROUPS)
    for group, w in GROUPS:
        r -= w
        if r <= 0:
            break
    objs = build_scene(group)
    for vi in range(args.views):
        for attempt in range(6):
            eye, at, focal = camera_pose(group, objs)
            set_camera(eye, at, focal)
            rep.orchestrator.step(rt_subframes=args.subframes, pause_timeline=True)
            rgb = np.asarray(rgb_ann.get_data())[:, :, :3].copy()
            set_seg_override(True)
            rep.orchestrator.step(rt_subframes=1, pause_timeline=True)
            set_seg_override(False)
            inst = inst_ann.get_data()
            raw = np.asarray(inst['data']).astype(np.int64)
            id2lab = inst['info'].get('idToLabels', {})
            id2sem = inst['info'].get('idToSemantics', {})
            vis = sum(int((raw == int(k)).sum()) for k, v in id2sem.items() if isinstance(v, dict) and v.get('class') in CLASSES)
            if vis >= 400:
                break
        out_mask = np.zeros(raw.shape[:2], np.uint16)
        insts = []
        nid = 0
        for rid in sorted(int(k) for k in np.unique(raw)):
            prim = id2lab.get(str(rid), id2lab.get(rid))
            sem = id2sem.get(str(rid), id2sem.get(rid)) or {}
            cls = sem.get('class') if isinstance(sem, dict) else None
            if cls not in CLASSES:
                continue
            nid += 1
            pix = int((raw == rid).sum())
            out_mask[raw == rid] = nid
            insts.append({'id': nid, 'raw_id': rid, 'class': cls, 'prim': prim, 'pixels': pix})
            stats[cls] += 1
        fid = f's{si:05d}_v{vi}'
        Image.fromarray(rgb).save(os.path.join(args.out, 'rgb', fid + '.png'))
        Image.fromarray(out_mask).save(os.path.join(args.out, 'mask', fid + '.png'))
        with open(os.path.join(args.out, 'meta', fid + '.json'), 'w') as f:
            json.dump({'frame': fid, 'scene': si, 'view': vi, 'group': group, 'seed': args.seed,
                       'camera': {'eye': [float(v) for v in eye], 'at': [float(v) for v in at], 'focal_mm': focal,
                                  'h_aperture_mm': 20.955, 'width': args.width, 'height': args.height},
                       'placed': [{'class': o[0], 'prim': o[1].GetPath().pathString} for o in objs],
                       'instances': insts, 'camera_attempts': attempt + 1, 'raw_id_to_labels': {str(k): v for k, v in id2lab.items()},
                       'raw_id_to_semantics': {str(k): v for k, v in id2sem.items()}}, f)
        n_frames += 1
    if si % 10 == 0:
        el = time.time() - t0
        print(f'[gen] scene {si} ({group}) frames {n_frames} {n_frames / max(el, 1e-6):.2f} fps', flush=True)

el = time.time() - t0
summary = {'frames': n_frames, 'scenes': args.scenes, 'views': args.views, 'seconds': el, 'instances_per_class': stats,
           'width': args.width, 'height': args.height, 'seed': args.seed, 'start_scene': args.start_scene}
with open(os.path.join(args.out, f'gen_summary_seed{args.seed}_s{args.start_scene}.json'), 'w') as f:
    json.dump(summary, f, indent=1)
print('[gen] done', json.dumps(summary), flush=True)
app.close()
