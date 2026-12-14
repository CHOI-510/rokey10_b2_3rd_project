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
from collections import defaultdict, deque
from typing import Optional

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade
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


def raise_arm_mount(stage, robot_prim: str, dz: float) -> Optional[dict]:
    """UR10e 장착점을 dz(m) 상향하고 mid_mount 위에 받침대 라이저 부품을 조립한다 (메모리 전용)."""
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
        ped = build_arm_pedestal(stage, f'{stop}/arm_pedestal', dz)
    return {
        'dz_m': dz,
        'moved_bodies': len(moved),
        'ur_base_joint_localPos0_z': round(float(v[2]) + dz, 4),
        'pedestal': ped,
        'saved_to_usd': False,
    }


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
