"""팀 단일 로봇 하드웨어 런타임 조립 모듈 (PR #35 매니퓰레이터 하드웨어 사양 100% 호환).

원본 팀 USD 파일을 수정하지 않고 메모리(루트/세션 레이어)에서만 두 로봇(robot1, robot2)에
동일한 하드웨어 커스텀 부품을 조립한다:
  1. UR10e 받침대 라이저 (+0.25 m): build_arm_pedestal / raise_arm_mount
     (하부 강판 0.24x0.24x0.015 + T-슬롯 알루미늄 압출기둥 0.14x0.14x0.217 + 삼각 거싯 4 + Ø200 상부 플랜지)
  2. Robotiq 2F-140 4절 링크 mimic 강성/감쇠 보강: configure_mimic_joints (freq=25000, damping=0.7)
  3. 공용 테이퍼 고무패드 (상단 2 mm -> 손끝 5 mm 사다리꼴 convexHull + 고무 마찰/비틀림/유연 접촉):
     apply_rubber_pads + attach_rubber_caps
  4. 팔 링크 visuals 인스턴스 해제: deinstance_link_visuals (GUI 표시 정합)
"""
import math
from pathlib import Path
from collections import defaultdict, deque
from typing import Optional

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
try:
    from pxr import PhysxSchema
except ImportError:
    PhysxSchema = None


MIMIC_FREQ_ATTR = 'physxMimicJoint:rotX:naturalFrequency'
MIMIC_DAMP_ATTR = 'physxMimicJoint:rotX:dampingRatio'
PAD_MAT_PATH = '/World/items/pad_rubber_material'


def build_arm_pedestal(stage, root: str, dz: float) -> dict:
    """협동로봇 받침대(robot riser/pedestal) CAD 형상 및 충돌체 생성 (UR 베이스 밑면과 3mm 간격 유지)."""
    steel, alu, dark, slot = (0.24, 0.25, 0.27), (0.74, 0.76, 0.79), (0.13, 0.13, 0.15), (0.30, 0.31, 0.33)
    plate_t, flange_t, gap = 0.015, 0.015, 0.003
    col_w, base_w = 0.14, 0.24
    z_top = dz - gap
    z_col0, z_col1 = plate_t, z_top - flange_t
    UsdGeom.Xform.Define(stage, root)
    parts = []

    def box(name, c, size, color, coll=True):
        g = UsdGeom.Cube.Define(stage, f'{root}/{name}')
        g.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(g.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(*c))
        xf.AddScaleOp().Set(Gf.Vec3d(*size))
        g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if coll:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        parts.append(name)

    def cyl(name, c, r, h, color, coll=True):
        g = UsdGeom.Cylinder.Define(stage, f'{root}/{name}')
        g.CreateRadiusAttr(r)
        g.CreateHeightAttr(h)
        g.CreateAxisAttr('Z')
        UsdGeom.Xformable(g.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(*c))
        g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if coll:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        parts.append(name)

    box('base_plate', (0, 0, plate_t / 2), (base_w, base_w, plate_t), steel)
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        cyl(f'base_bolt_{k}', (sx * 0.1, sy * 0.1, plate_t + 0.004), 0.008, 0.008, dark, coll=False)
    hcol = max(0.02, z_col1 - z_col0)
    box('column', (0, 0, (z_col0 + z_col1) / 2), (col_w, col_w, hcol), alu)
    for f, (ax, sgn) in enumerate((('x', 1), ('x', -1), ('y', 1), ('y', -1))):
        for o in (-0.035, 0.035):
            c = (
                (sgn * (col_w / 2 + 0.0005), o, (z_col0 + z_col1) / 2)
                if ax == 'x'
                else (o, sgn * (col_w / 2 + 0.0005), (z_col0 + z_col1) / 2)
            )
            sz = (0.002, 0.008, hcol * 0.98) if ax == 'x' else (0.008, 0.002, hcol * 0.98)
            box(f'tslot_{f}_{"a" if o < 0 else "b"}', c, sz, slot, coll=False)
    gl, gh, gt = (base_w - col_w) / 2 - 0.005, min(0.09, hcol * 0.5), 0.01
    for f, ang in enumerate((0.0, 90.0, 180.0, 270.0)):
        m = UsdGeom.Mesh.Define(stage, f'{root}/gusset_{f}')
        x0 = col_w / 2
        pts = [
            (x0, -gt / 2, z_col0), (x0 + gl, -gt / 2, z_col0), (x0, -gt / 2, z_col0 + gh),
            (x0, gt / 2, z_col0), (x0 + gl, gt / 2, z_col0), (x0, gt / 2, z_col0 + gh),
        ]
        m.CreatePointsAttr([Gf.Vec3f(*q) for q in pts])
        m.CreateFaceVertexCountsAttr([3, 3, 4, 4, 4])
        m.CreateFaceVertexIndicesAttr([0, 2, 1, 3, 4, 5, 0, 1, 4, 3, 1, 2, 5, 4, 0, 3, 5, 2])
        UsdGeom.Xformable(m.GetPrim()).AddRotateZOp().Set(ang)
        m.CreateDisplayColorAttr([Gf.Vec3f(*steel)])
        m.CreateDoubleSidedAttr(True)
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr('convexHull')
        parts.append(f'gusset_{f}')
    cyl('top_flange', (0, 0, z_top - flange_t / 2), 0.10, flange_t, dark)
    for k in range(4):
        a = math.radians(45 + 90 * k)
        cyl(f'flange_bolt_{k}', (0.085 * math.cos(a), 0.085 * math.sin(a), z_top), 0.005, 0.002, slot, coll=False)
    return {
        'path': root,
        'kind': 'robot riser: base_plate + T-slot column + 4 gussets + Ø200 adapter flange',
        'base_plate_m': [base_w, base_w, plate_t],
        'column_m': [col_w, col_w, round(hcol, 4)],
        'top_flange_d_m': 0.20,
        'top_gap_to_ur_m': gap,
        'parts_count': len(parts),
    }


def raise_arm_mount(stage, robot_prim: str, dz: float, pedestal: str = 'column', *, require_baked=False) -> Optional[dict]:
    """UR10e 장착점을 dz(m) 상향하고 mid_mount 위에 받침대를 조립한다 (메모리 전용).

    pedestal: 'column' = 기존 T-슬롯 기둥 라이저 · 'gripper' / 'suction' = 차체 폭 일체형 블록 + 트레이 홈 (build_tray_pedestal)
    """
    if dz <= 1e-6:
        return None
    jdir = stage.GetPrimAtPath(f'{robot_prim}/joints')
    adj = defaultdict(list)
    ubj = None
    for jp in Usd.PrimRange(jdir):
        if not jp.IsA(UsdPhysics.Joint):
            continue
        j = UsdPhysics.Joint(jp)
        b0 = [str(t) for t in j.GetBody0Rel().GetTargets()]
        b1 = [str(t) for t in j.GetBody1Rel().GetTargets()]
        if b0 and b1:
            adj[b0[0]].append(b1[0])
            adj[b1[0]].append(b0[0])
        if jp.GetName() == 'ur_base_joint':
            ubj = jp
    start, stop = f'{robot_prim}/ur_base_link', f'{robot_prim}/mid_mount'
    if ubj is None or not stage.GetPrimAtPath(stop).IsValid():
        raise RuntimeError(f'{robot_prim}: ur_base_joint or mid_mount not found for --arm-raise {dz}')
    seen, dq = {start}, deque([start])
    while dq:
        a = dq.popleft()
        for b in adj[a]:
            if b != stop and b not in seen:
                seen.add(b)
                dq.append(b)
    moved = []
    # PhysX -> USD 포즈 동기화가 가려지지 않도록 강체 초기 위치는 루트 레이어(임시 스테이지 메모리)에 기록
    with Usd.EditContext(stage, stage.GetRootLayer()):
        for path in sorted(seen):
            pr = stage.GetPrimAtPath(path)
            t = pr.GetAttribute('xformOp:translate')
            if t and t.Get() is not None:
                v = t.Get()
                t.Set(type(v)(v[0], v[1], v[2] + dz))
                moved.append(path.split('/')[-1])
                continue
            m = pr.GetAttribute('xformOp:transform')
            if m and m.Get() is not None:
                M = Gf.Matrix4d(m.Get())
                tr = M.ExtractTranslation()
                M.SetTranslateOnly(Gf.Vec3d(tr[0], tr[1], tr[2] + dz))
                m.Set(M)
                moved.append(path.split('/')[-1])
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        a = ubj.GetAttribute('physics:localPos0')
        v = a.Get()
        a.Set(Gf.Vec3f(float(v[0]), float(v[1]), float(v[2]) + dz))
        if pedestal == 'column':
            ped = build_arm_pedestal(stage, f'{stop}/arm_pedestal', dz)
        else:
            ped = load_tray_pedestal_usd(stage, f'{stop}/arm_pedestal', dz, pedestal)      # 커밋된 USD 우선
            if ped is None and require_baked:
                raise ValueError('tray mount height does not match the baked asset')
            if ped is None:                                                                # dz 가 다르거나 USD 없음 → 코드 생성
                ped = build_tray_pedestal(stage, robot_prim, f'{stop}/arm_pedestal', dz, variant=pedestal)
    return {
        'dz_m': dz,
        'moved_bodies': len(moved),
        'ur_base_joint_localPos0_z': round(float(v[2]) + dz, 4),
        'pedestal': ped,
        'saved_to_usd': False,
    }


# ── 일체형 페데스탈 + 트레이 홈 ───────────────────────────────────────────
# 좌표: mid_mount 프레임 (x = 차체 앞 · 원점 = UR 베이스 중심 · z 0 = mid_mount 원점)
# 홈 사각형: (x0, x1, y0, y1, 깊이 m) · 차체 상판(0.91 x 0.78 m) 안쪽 · 팔 베이스(반경 ~0.1 m) 뒤쪽에 배치
from shop_config import asset_path, load_common

TRAYS = load_common('robots/trays.yaml')
TRAY_LAYOUTS = TRAYS['layouts']
POCKET = TRAYS['profiles']['pocket']
RUBBER_MU_STATIC = TRAYS['surface']['static_friction']
RUBBER_MU_DYNAMIC = TRAYS['surface']['dynamic_friction']
TOOLBOX_CHAMFER = TRAYS['surface']['toolbox_chamfer_m']


def _rect_minus(outer, holes):
    """outer=(x0,x1,y0,y1) 에서 holes 를 뺀 영역을 격자 셀 직사각형 목록으로 (행 단위 병합)."""
    xs = sorted({outer[0], outer[1], *[h[0] for h in holes], *[h[1] for h in holes]})
    ys = sorted({outer[2], outer[3], *[h[2] for h in holes], *[h[3] for h in holes]})
    out = []
    for i in range(len(xs) - 1):
        run = None
        for j in range(len(ys) - 1):
            cx, cy = (xs[i] + xs[i + 1]) / 2, (ys[j] + ys[j + 1]) / 2
            inside = any(h[0] < cx < h[1] and h[2] < cy < h[3] for h in holes)
            if not inside and run is None:
                run = ys[j]
            if inside and run is not None:
                out.append((xs[i], xs[i + 1], run, ys[j]))
                run = None
        if run is not None:
            out.append((xs[i], xs[i + 1], run, ys[-1]))
    return out


PEDESTAL_USD_DIR = asset_path('pedestal_gripper').parent
PLAN_Z_BELOW_TOP = 0.13                             # 윤곽 계산에 쓰는 차체 메시 범위: 상판 윗면에서 아래로 (m)
ARM_SWEEP_R = 0.272                                 # j1 회전 시 팔 아래쪽(상완 하부)이 쓸고 가는 반경 (홈 자세 · tools/measure_arm_sweep.py 실측)
SWEEP_KEEPOUT = {'suction': ARM_SWEEP_R + 0.028, 'gripper': ARM_SWEEP_R + 0.028}    # 홈은 j1 축에서 이 거리 밖 (여유 28 mm)
PLAN_INSET = 0.005                                  # AMR 윤곽보다 안쪽으로 줄이는 양 (m)
PEDESTAL_USD_DZ = POCKET['arm_raise_m']                              # 커밋된 USD 가 구워진 팔 상향량 (m)


def load_tray_pedestal_usd(stage, root: str, dz: float, variant: str) -> Optional[dict]:
    """tools/make_pedestal_usd.py 가 만든 pedestal_<variant>.usda 를 mid_mount 아래에 참조로 붙인다.

    mid_mount 프레임 기준으로 구워져 있어 별도 변환이 필요 없다. dz 가 구운 값과 다르거나 파일이 없으면 None
    (호출 쪽이 build_tray_pedestal 로 코드 생성한다).
    """
    path = asset_path(POCKET['assets'][variant])
    if abs(dz - PEDESTAL_USD_DZ) > 1e-6 or not path.is_file():
        return None
    prim = UsdGeom.Xform.Define(stage, root).GetPrim()
    prim.GetReferences().AddReference(str(path))
    slots = {k: {'prim': f'{root}/slot_{k}', 'size_m': [round(v[1] - v[0], 3), round(v[3] - v[2], 3), v[4]]}
             for k, v in TRAY_LAYOUTS[variant].items()}
    for k, v in slots.items():
        slot = stage.GetPrimAtPath(v['prim'])
        size = slot.GetCustomDataByKey('tray:size_m') if slot else None
        if size is None or any(abs(a - b) > 1e-6 for a, b in zip(size, v['size_m'])):
            raise RuntimeError(f'{path.name}: 홈 prim {k} 없음 (USD 와 TRAY_LAYOUTS 불일치 · make_pedestal_usd.py 재실행)')
    info = dict(prim.GetCustomData().get('tray', {})) or {}
    return {'path': root, 'kind': f'integrated pedestal + tray ({variant}) · USD {path.name}', 'usd': str(path),
            'slots': slots, 'block_m': info.get('block_m'), 'parts_count': sum(1 for _ in Usd.PrimRange(prim)) - 1}


def _hull2d(pts):
    P = sorted(set((round(float(x), 5), round(float(y), 5)) for x, y in pts))

    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]                          # 반시계


def _clip_halfplane(poly, nx, ny, c):
    """nx*x + ny*y <= c 인 쪽만 남긴다 (Sutherland-Hodgman)."""
    out = []
    for i, p in enumerate(poly):
        q = poly[(i + 1) % len(poly)]
        dp, dq = nx * p[0] + ny * p[1] - c, nx * q[0] + ny * q[1] - c
        if dp <= 0:
            out.append(p)
        if (dp < 0 < dq) or (dq < 0 < dp):
            t = dp / (dp - dq)
            out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    return out


def _inset_hull(hull, d):
    """볼록 다각형(반시계)을 d 만큼 안쪽으로 줄인다 (모든 변을 d 안쪽으로 민 반평면의 교집합)."""
    big = [(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)]
    poly = big
    for i, p in enumerate(hull):
        q = hull[(i + 1) % len(hull)]
        ex, ey = q[0] - p[0], q[1] - p[1]
        L = math.hypot(ex, ey)
        if L < 1e-9:
            continue
        nx, ny = ey / L, -ex / L                     # 반시계 → 오른쪽 = 바깥 법선
        poly = _clip_halfplane(poly, nx, ny, nx * p[0] + ny * p[1] - d)
    return poly


def _clip_rect(rect, hull):
    return _clip_poly([(rect[0], rect[2]), (rect[1], rect[2]), (rect[1], rect[3]), (rect[0], rect[3])], hull)


def _clip_poly(poly, hull):
    for i, p in enumerate(hull):
        q = hull[(i + 1) % len(hull)]
        ex, ey = q[0] - p[0], q[1] - p[1]
        L = math.hypot(ex, ey)
        if L < 1e-9 or not poly:
            continue
        nx, ny = ey / L, -ex / L
        poly = _clip_halfplane(poly, nx, ny, nx * p[0] + ny * p[1])
    return poly


def _poly_area(poly):
    return 0.5 * sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1]
                     for i in range(len(poly)))


def _inside(hull, x, y, tol=1e-6):
    for i, p in enumerate(hull):
        q = hull[(i + 1) % len(hull)]
        if (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]) < -tol:
            return False
    return True


def _chamfered(k):
    return TOOLBOX_CHAMFER if k.startswith('toolbox') else 0.0


def build_tray_pedestal(stage, robot_prim: str, root: str, dz: float, variant: str = 'gripper') -> dict:
    """차체 상판 전체 폭 일체형 받침 블록(높이 = 팔 상향량) + 윗면 트레이 홈.

    블록 바닥 = 차체 상판(top_link 윗면) · 윗면 = UR 베이스 밑 3 mm · 팔 플랜지는 윗면 앞쪽에 얹힌다.
    홈은 윗면을 파낸 형태: 홈 바닥 아래는 통짜, 홈 깊이 층은 홈을 뺀 나머지 셀로 채운다 (모두 정적 충돌체).
    """
    if variant not in TRAY_LAYOUTS:
        raise ValueError(f'pedestal variant {variant!r} (gripper | suction)')
    body = stage.GetPrimAtPath(str(Sdf.Path(root).GetParentPath()))
    tc = Usd.TimeCode.Default()
    M = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(tc).GetInverse()
    bbc = UsdGeom.BBoxCache(tc, ['default', 'render'])
    rng = bbc.ComputeWorldBound(stage.GetPrimAtPath(f'{robot_prim}/top_link')).ComputeAlignedRange()
    lo, hi = rng.GetMin(), rng.GetMax()
    # 평면 윤곽 = 차체 윗부분(z 0.15 m 이상) 메시의 볼록껍질을 INSET 만큼 줄인 다각형 (AMR 의 좁아지는 앞뒤 끝 · 둥근 모서리까지 따라감)
    top_ws = []
    pts = [M.Transform(Gf.Vec3d(x, y, hi[2])) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]
    for nm in ('chassis_link', 'front_cover_link', 'rear_cover_link', 'left_side_cover_link', 'right_side_cover_link'):
        root_p = stage.GetPrimAtPath(f'{robot_prim}/{nm}')
        if not root_p.IsValid():
            continue
        for pr in Usd.PrimRange(root_p, Usd.TraverseInstanceProxies()):
            if not pr.IsA(UsdGeom.Mesh):
                continue
            P = UsdGeom.Mesh(pr).GetPointsAttr().Get()
            if not P:
                continue
            L2W = UsdGeom.Xformable(pr).ComputeLocalToWorldTransform(tc)
            for q in P:
                w = L2W.Transform(Gf.Vec3d(*q))
                if w[2] >= hi[2] - PLAN_Z_BELOW_TOP:
                    v = M.Transform(w)
                    top_ws.append((v[0], v[1]))
    if len(top_ws) < 8:
        raise RuntimeError(f'{robot_prim}: 차체 메시 윤곽을 읽지 못했습니다')
    hull = _inset_hull(_hull2d(top_ws), PLAN_INSET)
    x0, x1 = min(p[0] for p in hull), max(p[0] for p in hull)
    y0, y1 = min(p[1] for p in hull), max(p[1] for p in hull)
    z0 = max(p[2] for p in pts)
    z1 = dz - 0.003
    H = z1 - z0
    layout = TRAY_LAYOUTS[variant]
    for k, (a, b, c, d, dep) in layout.items():
        ch = _chamfered(k)
        if not all(_inside(hull, x, y) for x in (a - ch, b + ch) for y in (c - ch, d + ch)) or dep >= H - 0.02:
            raise RuntimeError(f'{robot_prim}: 홈 {k} 가 블록 윤곽(AMR 윤곽 - {PLAN_INSET} m) 밖이거나 너무 깊음 (H {H:.3f})')
    keep = SWEEP_KEEPOUT.get(variant)
    if keep is not None:
        for k, (a, b, c, d, dep) in layout.items():      # 홈 사각형과 j1 축(원점) 사이 최단 거리
            dist = math.hypot(max(a, -b, 0.0), max(c, -d, 0.0))
            if dist < keep - 1e-9:
                raise RuntimeError(f'{robot_prim}: 홈 {k} 가 j1 쓸림 반경 안 (거리 {dist:.3f} m < {keep:.3f} m)')
    body_c, floor_c = (0.20, 0.22, 0.25), (0.09, 0.09, 0.10)
    UsdGeom.Xform.Define(stage, root)
    parts = []

    def box(name, xa, xb, ya, yb, za, zb, color, coll=True):
        g = UsdGeom.Cube.Define(stage, f'{root}/{name}')
        g.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(g.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d((xa + xb) / 2, (ya + yb) / 2, (za + zb) / 2))
        xf.AddScaleOp().Set(Gf.Vec3d(xb - xa, yb - ya, zb - za))
        g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if coll:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        parts.append(name)

    def prism(name, poly, za, zb, color, coll=True):
        """볼록 다각형 단면 기둥 (convexHull 충돌체)."""
        n = len(poly)
        m = UsdGeom.Mesh.Define(stage, f'{root}/{name}')
        m.CreatePointsAttr([Gf.Vec3f(x, y, za) for x, y in poly] + [Gf.Vec3f(x, y, zb) for x, y in poly])
        counts, idx = [n, n], list(range(n - 1, -1, -1)) + list(range(n, 2 * n))
        for i in range(n):
            j = (i + 1) % n
            counts.append(4)
            idx += [i, j, n + j, n + i]
        m.CreateFaceVertexCountsAttr(counts)
        m.CreateFaceVertexIndicesAttr(idx)
        m.CreateSubdivisionSchemeAttr('none')
        m.CreateDoubleSidedAttr(True)
        m.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if coll:
            UsdPhysics.CollisionAPI.Apply(m.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr('convexHull')
        parts.append(name)

    # 깊이별로 층을 나눈다: 가장 깊은 홈 바닥까지는 통짜, 그 위는 (그 깊이에서 열려 있는 홈) 을 뺀 셀 · 모두 AMR 윤곽 다각형으로 자른다
    depths = sorted({v[4] for v in layout.values()}, reverse=True)
    prism('block', hull, z0, z1 - depths[0], (0.03, 0.03, 0.035))
    ch_all = max((_chamfered(k) for k in layout), default=0.0)
    levels = sorted(set(depths) | ({ch_all} if ch_all > 0 else set()), reverse=True) + [0.0]
    for li in range(len(levels) - 1):
        za, zb = z1 - levels[li], z1 - levels[li + 1]
        holes = []
        for k, v in layout.items():
            if v[4] >= levels[li] - 1e-9:
                ch = _chamfered(k) if levels[li + 1] < ch_all - 1e-9 + 1e-12 and levels[li + 1] < ch_all else 0.0
                holes.append((v[0] - ch, v[1] + ch, v[2] - ch, v[3] + ch))
        ci = 0
        for cell in _rect_minus((x0, x1, y0, y1), holes):
            poly = _clip_rect(cell, hull)
            if len(poly) >= 3 and abs(_poly_area(poly)) > 1e-6:
                prism(f'layer{li}_{ci}', poly, za, zb, body_c)
                ci += 1

    def tri_prism(name, pts):
        """삼각기둥 (pts = 6 점: 한쪽 삼각형 3 + 반대쪽 삼각형 3 · 같은 순서) · convexHull 충돌체."""
        m = UsdGeom.Mesh.Define(stage, f'{root}/{name}')
        m.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
        m.CreateFaceVertexCountsAttr([3, 3, 4, 4, 4])
        m.CreateFaceVertexIndicesAttr([0, 2, 1, 3, 4, 5, 0, 1, 4, 3, 1, 2, 5, 4, 2, 0, 3, 5])
        m.CreateSubdivisionSchemeAttr('none')
        m.CreateDoubleSidedAttr(True)
        m.CreateDisplayColorAttr([Gf.Vec3f(*body_c)])
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr('convexHull')
        parts.append(name)

    for k, (a, b, c, d, dep) in layout.items():           # 입구 45° 모따기: 확장한 윗층 구멍 안쪽을 경사 쐐기로 되메운다
        ch = _chamfered(k)
        if ch <= 0:
            continue
        zt, zb_ = z1, z1 - ch
        tri_prism(f'chamfer_{k}_ylo', [(a - ch, c, zb_), (a - ch, c - ch, zb_), (a - ch, c - ch, zt),
                                       (b + ch, c, zb_), (b + ch, c - ch, zb_), (b + ch, c - ch, zt)])
        tri_prism(f'chamfer_{k}_yhi', [(a - ch, d, zb_), (a - ch, d + ch, zb_), (a - ch, d + ch, zt),
                                       (b + ch, d, zb_), (b + ch, d + ch, zb_), (b + ch, d + ch, zt)])
        tri_prism(f'chamfer_{k}_xlo', [(a, c - ch, zb_), (a - ch, c - ch, zb_), (a - ch, c - ch, zt),
                                       (a, d + ch, zb_), (a - ch, d + ch, zb_), (a - ch, d + ch, zt)])
        tri_prism(f'chamfer_{k}_xhi', [(b, c - ch, zb_), (b + ch, c - ch, zb_), (b + ch, c - ch, zt),
                                       (b, d + ch, zb_), (b + ch, d + ch, zb_), (b + ch, d + ch, zt)])
    # 고무 마찰 재질: 블록 전체 충돌체(바닥 · 벽)에 물리 재질로 묶는다. frictionCombineMode=max → 물체(공구상자·박스)의 기본 재질과 결합해도 고무 값이 쓰임
    mat = UsdShade.Material.Define(stage, f'{root}/rubber_mat')
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(RUBBER_MU_STATIC)
    pm.CreateDynamicFrictionAttr(RUBBER_MU_DYNAMIC)
    pm.CreateRestitutionAttr(0.0)
    if PhysxSchema is not None:
        PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr('max')
    else:
        mat.GetPrim().CreateAttribute('physxMaterial:frictionCombineMode', Sdf.ValueTypeNames.Token).Set('max')
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(root)).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
    rubber_c = (0.03, 0.03, 0.035)
    for k, (a, b, c, d, dep) in layout.items():           # 홈 바닥 표시판 (시각 전용) · 슬롯 기준 Xform
        box(f'floor_{k}', a, b, c, d, z1 - dep, z1 - dep + 0.001, rubber_c, coll=False)         # 고무 바닥 표시(시각)
        slot = UsdGeom.Xform.Define(stage, f'{root}/slot_{k}')
        slot.AddTranslateOp().Set(Gf.Vec3d((a + b) / 2, (c + d) / 2, z1 - dep))
        slot.GetPrim().SetCustomDataByKey('tray:size_m', Gf.Vec3d(b - a, d - c, dep))
    if keep is not None:                                   # j1 쓸림 영역 표시 (시각 전용 · 블록 윤곽으로 자름)
        ring = [(ARM_SWEEP_R * math.cos(2 * math.pi * i / 64), ARM_SWEEP_R * math.sin(2 * math.pi * i / 64)) for i in range(64)]
        ring = _clip_poly(ring, hull)
        if len(ring) >= 3:
            prism('sweep_zone', ring, z1, z1 + 0.0006, (0.62, 0.22, 0.20), coll=False)
    cyl_r = 0.10                                           # UR 베이스 받침 플랜지 (블록 윗면)
    g = UsdGeom.Cylinder.Define(stage, f'{root}/top_flange')
    g.CreateRadiusAttr(cyl_r)
    g.CreateHeightAttr(0.002)
    g.CreateAxisAttr('Z')
    UsdGeom.Xformable(g.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0, 0, z1 + 0.001))
    g.CreateDisplayColorAttr([Gf.Vec3f(0.13, 0.13, 0.15)])
    return {
        'path': root,
        'kind': f'integrated pedestal + tray ({variant})',
        'block_m': [round(x1 - x0, 3), round(y1 - y0, 3), round(H, 3)],
        'block_x_range_m': [round(x0, 3), round(x1, 3)],
        'outline_pts': len(hull),
        'slots': {k: {'prim': f'{root}/slot_{k}', 'size_m': [round(v[1] - v[0], 3), round(v[3] - v[2], 3), v[4]]}
                  for k, v in layout.items()},
        'parts_count': len(parts),
    }


def install_suction_tool(stage, robot_prim: str, tool_len: float = 0.137, cup_xy: float = 0.045) -> dict:
    """2F-140 손가락을 끄고 tool0 에 4컵 흡착 툴 형상을 단다 (세션 레이어).

    ~/ws_suction suction_box_demo.py 의 툴 구성과 같다 (VGC10 급 · 컵 끝면 = tool0 +z 0.137 m).
    """
    off = []
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        rp = stage.GetPrimAtPath(robot_prim)
        for p in list(rp.GetChildren()) + list(stage.GetPrimAtPath(f'{robot_prim}/joints').GetChildren()):
            n = p.GetName()
            if (n.startswith(('gripper_left', 'gripper_right', 'gripper_robotiq_140', 'gripper_finger'))
                    or n == 'robotiq_140_to_gripper_center'):
                p.SetActive(False)
                off.append(n)
        tool = f'{robot_prim}/ur_tool0/SuctionTool'
        UsdGeom.Xform.Define(stage, tool)

        def part(name, kind, pos, size, color):
            if kind == 'cyl':
                g = UsdGeom.Cylinder.Define(stage, f'{tool}/{name}')
                g.CreateRadiusAttr(size[0])
                g.CreateHeightAttr(size[1])
                g.CreateAxisAttr('Z')
            else:
                g = UsdGeom.Cube.Define(stage, f'{tool}/{name}')
                g.CreateSizeAttr(1.0)
            xf = UsdGeom.Xformable(g.GetPrim())
            xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
            if kind != 'cyl':
                xf.AddScaleOp().Set(Gf.Vec3f(*size))
            g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
            UsdPhysics.MassAPI.Apply(g.GetPrim()).CreateMassAttr(0.3)
        part('body', 'cyl', (0, 0, 0.056), (0.05, 0.088), (0.15, 0.15, 0.17))
        part('plate', 'box', (0, 0, 0.106), (0.15, 0.15, 0.012), (0.2, 0.2, 0.22))
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            part(f'cup{i}', 'cyl', (sx * cup_xy, sy * cup_xy, tool_len - 0.0125), (0.02, 0.025), (0.1, 0.35, 0.75))
        # 컵 끝면 중앙 TCP 기준점
        tcp = UsdGeom.Xform.Define(stage, f'{robot_prim}/ur_tool0/suction_center')
        tcp.ClearXformOpOrder()
        tcp.AddTranslateOp().Set(Gf.Vec3d(0, 0, tool_len))
        # 2F-140 비활성화 시 d455_bracket_joint 의 body0(gripper_robotiq_140_base_link)가 끊겨
        # 손목 카메라가 바닥 아래로 추락하므로 suction_multibox.py(Gate 3) 와 동일하게
        # gripper_robotiq_base_link 에 브래킷으로 재부착한다.
        br_prim = stage.GetPrimAtPath(f'{robot_prim}/joints/d455_bracket_joint')
        if br_prim and br_prim.IsValid():
            br = UsdPhysics.FixedJoint(br_prim)
            br.CreateBody0Rel().SetTargets([Sdf.Path(f'{robot_prim}/gripper_robotiq_base_link')])
            br.CreateLocalRot0Attr(Gf.Quatf(0, 0, 0, 1))
            br.CreateLocalPos0Attr(Gf.Vec3f(0.15, 0, 0))
        mnt_prim = stage.GetPrimAtPath(f'{robot_prim}/joints/d455_mount_joint')
        if mnt_prim and mnt_prim.IsValid():
            UsdPhysics.FixedJoint(mnt_prim).CreateLocalRot0Attr(Gf.Quatf(0.9238795, 0, 0.3826834, 0))
        br_vis_path = f'{robot_prim}/gripper_robotiq_base_link/SuctionCameraBracket'
        if stage.GetPrimAtPath(f'{robot_prim}/gripper_robotiq_base_link').IsValid() and not stage.GetPrimAtPath(br_vis_path).IsValid():
            bracket = UsdGeom.Cube.Define(stage, br_vis_path)
            bracket.CreateSizeAttr(1.0)
            bracket.AddTranslateOp().Set(Gf.Vec3d(0.075, 0, 0))
            bracket.AddScaleOp().Set(Gf.Vec3f(0.15, 0.018, 0.012))
            bracket.CreateDisplayColorAttr([Gf.Vec3f(0.25, 0.25, 0.27)])
            UsdPhysics.CollisionAPI.Apply(bracket.GetPrim())
        housing_path = f'{robot_prim}/d455_mount_link/WristD455/RSD455/CollisionHousing'
        if stage.GetPrimAtPath(f'{robot_prim}/d455_mount_link/WristD455/RSD455').IsValid() and not stage.GetPrimAtPath(housing_path).IsValid():
            housing = UsdGeom.Cube.Define(stage, housing_path)
            housing.CreateSizeAttr(1.0)
            housing.AddScaleOp().Set(Gf.Vec3f(0.0265, 0.1245, 0.0295))
            housing.CreateVisibilityAttr().Set('invisible')
            UsdPhysics.CollisionAPI.Apply(housing.GetPrim())
    return {'tool': f'{robot_prim}/ur_tool0/SuctionTool', 'tcp': f'{robot_prim}/ur_tool0/suction_center',
            'disabled_2f140_prims': len(off)}


def install_surface_gripper(stage, robot_prim, tool_len=0.137, cup_xy=0.045):
    """Author the four compliant attachment joints used by the suction carry test."""
    from usd.schema.isaac import robot_schema
    tool = f'{robot_prim}/ur_tool0'
    wrist = f'{robot_prim}/ur_wrist_3_link'
    gripper = f'{tool}/SurfaceGripper'
    robot_schema.CreateSurfaceGripper(stage, gripper)
    jroot = f'{robot_prim}/SuctionJoints'
    UsdGeom.Scope.Define(stage, jroot)
    jpaths = []
    cache = UsdGeom.XformCache()
    tool_to_wrist = (cache.GetLocalToWorldTransform(stage.GetPrimAtPath(tool))
                     * cache.GetLocalToWorldTransform(stage.GetPrimAtPath(wrist)).GetInverse())
    wrist_rotation = Gf.Quatf(tool_to_wrist.ExtractRotationQuat())
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        cup_tip = Gf.Vec3f(sx * cup_xy, sy * cup_xy, tool_len)
        jp = stage.DefinePrim(f'{jroot}/cup{i}', 'PhysicsJoint')
        robot_schema.ApplyAttachmentPointAPI(jp)
        jp.GetAttribute('isaac:forwardAxis').Set('Z')
        jp.GetAttribute('isaac:clearanceOffset').Set(0.004)
        for ax in ('transX', 'transY', 'transZ', 'rotX', 'rotY', 'rotZ'):
            UsdPhysics.LimitAPI.Apply(jp, ax)
        for ax in ('transX', 'transY'):
            jp.GetAttribute(f'limit:{ax}:physics:low').Set(1.0)
            jp.GetAttribute(f'limit:{ax}:physics:high').Set(-1.0)       # 잠금
        jp.GetAttribute('limit:transZ:physics:low').Set(0.0)
        jp.GetAttribute('limit:transZ:physics:high').Set(0.004)
        for ax in ('rotX', 'rotY', 'rotZ'):
            jp.GetAttribute(f'limit:{ax}:physics:low').Set(-2.0)
            jp.GetAttribute(f'limit:{ax}:physics:high').Set(2.0)
        for ax, k, d in (('transZ', 20000.0, 200.0), ('rotX', 2000.0, 20.0), ('rotY', 2000.0, 20.0), ('rotZ', 2000.0, 20.0)):
            dr = UsdPhysics.DriveAPI.Apply(jp, ax)
            dr.CreateStiffnessAttr(k)
            dr.CreateDampingAttr(d)
        j = UsdPhysics.Joint(jp)
        j.CreateBody0Rel().SetTargets([Sdf.Path(tool)])
        j.CreateLocalPos0Attr(cup_tip)
        j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        # Match the cup point on the wrist until the plugin attaches a payload.
        j.CreateBody1Rel().SetTargets([Sdf.Path(wrist)])
        j.CreateLocalPos1Attr(Gf.Vec3f(tool_to_wrist.Transform(Gf.Vec3d(cup_tip))))
        j.CreateLocalRot1Attr(wrist_rotation)
        j.CreateExcludeFromArticulationAttr(True)
        j.CreateBreakForceAttr(3.4e38)
        j.CreateBreakTorqueAttr(3.4e38)
        jpaths.append(jp.GetPath())
    stage.GetPrimAtPath(gripper).GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).SetTargets(jpaths)
    return gripper


def deinstance_link_visuals(stage, robot_prim: str) -> int:
    """팔·그리퍼 링크 visuals 인스턴스 해제 (GUI에서 상향된 팔 시각 메시 정합 보장)."""
    prefixes = ('ur_', 'gripper_', 'd455_')
    paths = [
        p.GetPath()
        for link in stage.GetPrimAtPath(robot_prim).GetChildren()
        if link.GetName().startswith(prefixes)
        for p in Usd.PrimRange(link)
        if p.IsInstance() and p.GetName() == 'visuals'
    ]
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for q in paths:
            stage.GetPrimAtPath(q).SetInstanceable(False)
    return len(paths)


def configure_mimic_joints(stage, robot_prim: str, freq: float = 25000.0, damping: float = 0.7) -> int:
    """2F-140 손끝 4절 링크 mimic 제약 강성·감쇠 보강 (파지 시 손끝 벌어짐 및 진동 억제)."""
    jdir = stage.GetPrimAtPath(f'{robot_prim}/joints')
    updated = 0
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for jp in Usd.PrimRange(jdir):
            has_mimic = (
                jp.HasAPI(PhysxSchema.PhysxMimicJointAPI)
                if PhysxSchema is not None
                else bool(jp.GetAttribute(MIMIC_FREQ_ATTR))
            )
            if not has_mimic:
                continue
            if freq and freq > 0:
                attr_f = jp.GetAttribute(MIMIC_FREQ_ATTR)
                if attr_f:
                    attr_f.Set(float(freq))
            if damping is not None:
                attr_d = jp.GetAttribute(MIMIC_DAMP_ATTR)
                if attr_d:
                    attr_d.Set(float(damping))
            updated += 1
    return updated


def apply_rubber_pads(
    stage,
    robot_prim: str,
    mu: float = 1.60,
    torsion: float = 0.055,
    compliant_k: float = 40000.0,
    compliant_d: float = 200.0,
) -> list:
    """기본 패드 충돌체에 고무 재질(마찰 + 유연 접촉 + 면내 비틀림 반경)을 세션 레이어에 적용한다."""
    UsdGeom.Xform.Define(stage, '/World/items')
    done = []
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        mat = UsdShade.Material.Define(stage, PAD_MAT_PATH)
        pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm.CreateStaticFrictionAttr().Set(float(mu))
        pm.CreateDynamicFrictionAttr().Set(float(0.95 * mu))
        if PhysxSchema is not None:
            pxm = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
            pxm.CreateFrictionCombineModeAttr().Set('max')
            if compliant_k and compliant_k > 0:
                pxm.CreateCompliantContactStiffnessAttr().Set(float(compliant_k))
                pxm.CreateCompliantContactDampingAttr().Set(float(compliant_d))

        paths = []
        for side in ('left', 'right'):
            pad = stage.GetPrimAtPath(f'{robot_prim}/gripper_{side}_inner_finger_pad')
            for p in Usd.PrimRange(pad, Usd.TraverseInstanceProxies()):
                if p.HasAPI(UsdPhysics.CollisionAPI):
                    paths.append(p.GetPath())
        for path in paths:
            anc = stage.GetPrimAtPath(path).GetParent()
            while anc and anc.IsValid() and not anc.IsInstance():
                anc = anc.GetParent()
            if anc and anc.IsValid():
                anc.SetInstanceable(False)
        for path in paths:
            tgt = stage.GetPrimAtPath(path)
            if PhysxSchema is not None:
                api = PhysxSchema.PhysxCollisionAPI.Apply(tgt)
                api.CreateTorsionalPatchRadiusAttr().Set(float(torsion))
                api.CreateMinTorsionalPatchRadiusAttr().Set(float(torsion * 0.7))
            UsdShade.MaterialBindingAPI.Apply(tgt).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
            done.append(str(path))
    return done


def attach_rubber_caps(
    stage,
    robot_prim: str,
    world_pose_fn,
    pad_cap: str = 'taper',
    cap_layer: float = 0.002,
    cap_taper: float = 0.003,
    torsion: float = 0.055,
) -> Optional[dict]:
    """2F-140 좌/우 패드 안쪽 면에 공용 고무 패드 캡(taper: 상단 2mm -> 손끝 5mm 사다리꼴 convexHull)을 부착한다."""
    if pad_cap == 'none':
        return None
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    info = {}
    boxes = {}
    for side in ('left', 'right'):
        pad = stage.GetPrimAtPath(f'{robot_prim}/gripper_{side}_inner_finger_pad')
        box = next(
            (
                p for p in Usd.PrimRange(pad, Usd.TraverseInstanceProxies())
                if '/collisions/' in str(p.GetPath()) and p.IsA(UsdGeom.Cube) and 'rubber_cap' not in str(p.GetPath())
            ),
            None,
        )
        if box is None:
            raise RuntimeError(f'{robot_prim}: pad box not found on {side}')
        h = float(UsdGeom.Cube(box).GetSizeAttr().Get()) / 2.0
        M = cache.GetLocalToWorldTransform(box)
        corners = np.array(
            [list(M.Transform(Gf.Vec3d(sx * h, sy * h, sz * h))) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        )
        boxes[side] = (pad, corners)

    gbase = world_pose_fn(f'{robot_prim}/gripper_robotiq_base_link')
    mat = UsdShade.Material(stage.GetPrimAtPath(PAD_MAT_PATH))

    def apply_torsion(prim):
        if PhysxSchema is not None:
            api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            api.CreateTorsionalPatchRadiusAttr().Set(float(torsion))
            api.CreateMinTorsionalPatchRadiusAttr().Set(float(torsion * 0.7))

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for side in ('left', 'right'):
            pad, C = boxes[side]
            other = boxes['right' if side == 'left' else 'left'][1].mean(0)
            c = C.mean(0)
            e = [C[1] - C[0], C[2] - C[0], C[4] - C[0]]
            L = [float(np.linalg.norm(v)) for v in e]
            U = [v / n for v, n in zip(e, L)]
            inward = other - c
            i_in = int(np.argmax([abs(float(np.dot(u, inward))) for u in U]))
            rest = [i for i in range(3) if i != i_in]
            i_tip = max(rest, key=lambda i: L[i])
            i_w = [i for i in rest if i != i_tip][0]
            u_in = U[i_in] * np.sign(float(np.dot(U[i_in], inward)))
            u_tip = U[i_tip] * (1.0 if float(np.dot(U[i_tip], c - gbase[0])) > 0 else -1.0)
            u_w = np.cross(u_in, u_tip)
            col_parent = f'{pad.GetPath()}/collisions'

            if pad_cap == 'taper':
                cap_toe = cap_layer + cap_taper
                cap_toe_h = L[i_tip]
                face0 = c + u_in * (0.5 * L[i_in]) + u_tip * (0.5 * L[i_tip])
                sec = [(0.0, 0.0), (cap_toe, 0.0), (cap_layer, -cap_toe_h), (0.0, -cap_toe_h)]
                Pw = np.array([face0 + u_in * a + u_tip * b + u_w * (sw * 0.5 * L[i_w]) for sw in (-1, 1) for a, b in sec])
                idx = [0, 1, 2, 3, 7, 6, 5, 4, 0, 4, 5, 1, 1, 5, 6, 2, 2, 6, 7, 3, 3, 7, 4, 0]
                for kind, parent in (('col', col_parent), ('vis', str(pad.GetPath()))):
                    path = f'{parent}/rubber_cap_taper' if kind == 'col' else f'{parent}/rubber_cap_taper_visual'
                    inv = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(parent)).GetInverse()
                    mesh = UsdGeom.Mesh.Define(stage, path)
                    mesh.CreatePointsAttr([Gf.Vec3f(*inv.Transform(Gf.Vec3d(*map(float, q)))) for q in Pw])
                    mesh.CreateFaceVertexCountsAttr([4] * 6)
                    mesh.CreateFaceVertexIndicesAttr(idx)
                    if kind == 'col':
                        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
                        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr().Set('convexHull')
                        mesh.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
                        apply_torsion(mesh.GetPrim())
                        if mat:
                            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(
                                mat, UsdShade.Tokens.strongerThanDescendants, 'physics'
                            )
                    else:
                        mesh.CreateDisplayColorAttr().Set([Gf.Vec3f(0.04, 0.04, 0.045)])
                        mesh.CreateDoubleSidedAttr().Set(True)
            elif pad_cap == 'flat':
                ctr = c + u_in * (0.5 * L[i_in] + 0.5 * cap_layer)
                W = Gf.Matrix4d(1.0)
                rows = [u_in * cap_layer, u_tip * L[i_tip], u_w * L[i_w]]
                for r in range(3):
                    W.SetRow(r, Gf.Vec4d(float(rows[r][0]), float(rows[r][1]), float(rows[r][2]), 0.0))
                W.SetRow(3, Gf.Vec4d(float(ctr[0]), float(ctr[1]), float(ctr[2]), 1.0))
                for kind, parent in (('col', col_parent), ('vis', str(pad.GetPath()))):
                    path = f'{parent}/rubber_cap_layer' if kind == 'col' else f'{parent}/rubber_cap_layer_visual'
                    local = W * cache.GetLocalToWorldTransform(stage.GetPrimAtPath(parent)).GetInverse()
                    cube = UsdGeom.Cube.Define(stage, path)
                    cube.CreateSizeAttr(1.0)
                    xf = UsdGeom.Xformable(cube)
                    xf.ClearXformOpOrder()
                    xf.AddTransformOp().Set(local)
                    if kind == 'col':
                        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
                        cube.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
                        apply_torsion(cube.GetPrim())
                        if mat:
                            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
                                mat, UsdShade.Tokens.strongerThanDescendants, 'physics'
                            )
                    else:
                        cube.CreateDisplayColorAttr().Set([Gf.Vec3f(0.04, 0.04, 0.045)])
            info[side] = {'pad_box_m': [round(L[i_in], 4), round(L[i_tip], 4), round(L[i_w], 4)]}
    info.update(
        kind=pad_cap,
        layer_m=cap_layer,
        taper_extra_m=(cap_taper if pad_cap == 'taper' else 0.0),
        torsional_patch_radius_m=torsion,
        saved_to_usd=False,
    )
    return info
