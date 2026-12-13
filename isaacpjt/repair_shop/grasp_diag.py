"""grasp_standalone.py 의 opt-in 진단 도구 (기본 판정에는 쓰이지 않는다 · Isaac 전용)

- USD 파일은 바꾸지 않는다. mimic 설정 · contact report 는 세션 레이어(저장 안 됨)에만 쓴다.
- 로컬 Isaac 5.1 PhysxMimicJointAPI 스키마에는 naturalFrequency / dampingRatio 속성이 없다 (gearing · offset · referenceJoint 만 있고
  mimic 은 하드 제약 · 양방향). 우리 USD 의 25 / 0.005 는 custom 속성이라 적용 여부가 미확인이다. 런타임에서 값을 바꿔 결과가
  달라지는지로만 판단한다 (override_mimic_frequency).
- 여기 값은 '원인 확정'이 아니라 측정값이다. 판정(PASS/FAIL)은 grasp_standalone.py 가 그대로 한다.
"""
import math

import numpy as np

from arm_link import world_pose

MIMIC_ATTR = 'physxMimicJoint:rotX:naturalFrequency'


def quat_matrix(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mimic_report(stage, robot_prim):
    """로봇 관절 중 mimic 설정이 있는 prim 의 naturalFrequency · dampingRatio · gearing."""
    out = {}
    for prim in stage.GetPrimAtPath(f'{robot_prim}/joints').GetChildren():
        attr = prim.GetAttribute(MIMIC_ATTR)
        if attr and attr.IsValid():
            out[prim.GetName()] = {
                'naturalFrequency': attr.Get(),
                'dampingRatio': prim.GetAttribute('physxMimicJoint:rotX:dampingRatio').Get(),
                'gearing': prim.GetAttribute('physxMimicJoint:rotX:gearing').Get()}
    return out


def override_mimic_frequency(stage, robot_prim, freq):
    """세션 레이어에서만 mimic naturalFrequency 를 바꾼다 (USD 파일에는 저장되지 않음)."""
    from pxr import Usd
    before = mimic_report(stage, robot_prim)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for name in before:
            stage.GetPrimAtPath(f'{robot_prim}/joints/{name}').GetAttribute(MIMIC_ATTR).Set(float(freq))
    return before, mimic_report(stage, robot_prim)


def item_width(item_usd, handle_x, slab=0.02):
    """물체 USD 메시에서 손잡이 구간(x±slab)의 로컬 y 폭 (닫힘 방향 폭 · m)."""
    from pxr import Usd, UsdGeom
    st = Usd.Stage.Open(item_usd)
    pts = []
    for prim in st.Traverse():
        if prim.IsA(UsdGeom.Mesh):
            pts.append(np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=float))
    p = np.vstack(pts)
    sel = p[np.abs(p[:, 0] - handle_x) < slab]
    return float(sel[:, 1].max() - sel[:, 1].min())


class PadGap:
    """양쪽 패드 충돌 메시 사이의 실제 안쪽 간격 (닫힘 방향 투영 · m). 패드 prim 의 시뮬레이션 포즈를 쓴다."""

    def __init__(self, stage, robot_prim, max_points=600):
        from pxr import Gf, Usd, UsdGeom
        self.pads = {}
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        for side in ('left', 'right'):
            path = f'{robot_prim}/gripper_{side}_inner_finger_pad'
            pad = stage.GetPrimAtPath(path)
            pad_inv = cache.GetLocalToWorldTransform(pad).GetInverse()
            pts = []
            for prim in Usd.PrimRange(pad, Usd.TraverseInstanceProxies()):   # collisions Xform 은 instanceable
                if '/collisions/' not in str(prim.GetPath()):
                    continue
                if prim.IsA(UsdGeom.Mesh):
                    local = [tuple(v) for v in UsdGeom.Mesh(prim).GetPointsAttr().Get()]
                elif prim.IsA(UsdGeom.Cube):           # 패드 충돌체는 Cube(instance proxy)
                    h = float(UsdGeom.Cube(prim).GetSizeAttr().Get()) / 2
                    local = [(sx * h, sy * h, sz * h) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
                else:
                    continue
                m = cache.GetLocalToWorldTransform(prim) * pad_inv
                for v in local:
                    t = m.Transform(Gf.Vec3d(*v))
                    pts.append((t[0], t[1], t[2]))
            arr = np.array(pts, dtype=float)
            if len(arr) > max_points:
                arr = arr[np.linspace(0, len(arr) - 1, max_points).astype(int)]
            self.pads[side] = (path, arr)
        self.ok = all(len(v[1]) for v in self.pads.values())

    def gap(self):
        if not self.ok:
            return None
        pts = {}
        for side, (path, local) in self.pads.items():
            pose = world_pose(path)
            if pose is None:
                return None
            pts[side] = pose[0] + local @ quat_matrix(pose[1]).T
        c_l, c_r = pts['left'].mean(0), pts['right'].mean(0)
        u = (c_r - c_l) / np.linalg.norm(c_r - c_l)
        return float((pts['right'] @ u).min() - (pts['left'] @ u).max())

    def lowest_z(self):
        """두 패드 충돌 메시의 가장 낮은 월드 z (m)."""
        if not self.ok:
            return None
        zs = []
        for path, local in self.pads.values():
            pose = world_pose(path)
            if pose is not None:
                zs.append(float((pose[0] + local @ quat_matrix(pose[1]).T)[:, 2].min()))
        return min(zs) if zs else None


class ContactMonitor:
    """그리퍼 링크의 PhysX contact report 를 단계별로 모은다 (세션 레이어에 ContactReportAPI 적용 · 저장 안 됨)."""

    def __init__(self, stage, robot_prim):
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysxSchema, Usd, UsdPhysics
        self.robot_prim = robot_prim
        self.step = 'init'
        self.data = {}
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for prim in stage.GetPrimAtPath(robot_prim).GetChildren():
                if prim.GetName().startswith('gripper_') and prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
                    api.CreateThresholdAttr(0.0)
        self._sub = get_physx_simulation_interface().subscribe_contact_report_events(self._on_contact)

    def _short(self, path):
        return path.replace('/World/', '', 1).replace(f'{self.robot_prim.replace("/World/", "")}/', 'R:', 1)

    def _on_contact(self, headers, contact_data):
        from pxr import PhysicsSchemaTools
        for h in headers:
            try:
                a0 = self._short(str(PhysicsSchemaTools.intToSdfPath(h.collider0)))
                a1 = self._short(str(PhysicsSchemaTools.intToSdfPath(h.collider1)))
                kind = str(h.type).split('.')[-1]
                imp = 0.0
                pts = []
                for c in contact_data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]:
                    imp = max(imp, float(math.sqrt(c.impulse[0] ** 2 + c.impulse[1] ** 2 + c.impulse[2] ** 2)))
                    pts.append((float(c.position[0]), float(c.position[1]), float(c.position[2]), float(c.separation)))
                rec = self.data.setdefault(self.step, {}).setdefault(tuple(sorted((a0, a1))), {'events': 0, 'max_impulse': 0.0})
                if pts:
                    rec['last_points'] = pts[:8]                    # 월드 좌표 접촉점 + separation (진단용 · 마지막 이벤트)
                rec['events'] += 1
                rec['max_impulse'] = max(rec['max_impulse'], imp)
                rec['last'] = kind
            except Exception:  # noqa: BLE001 - 진단 콜백은 시뮬레이션을 멈추면 안 된다
                continue

    def summary(self, step, limit=10):
        rows = self.data.get(step, {})
        ranked = sorted(rows.items(), key=lambda kv: -kv[1]['max_impulse'])[:limit]
        return [{'pair': list(k), **v} for k, v in ranked]


def gripper_dofs(robot):
    names = [n for n in robot.dof_names if 'finger' in n or 'knuckle' in n]
    return names, np.array([robot.dof_names.index(n) for n in names], dtype=np.int32)


class ArmTrace:
    """[진단] 단계별 팔 관절 목표/실제 · TCP 를 tick 마다 모아 떨림 지표를 낸다 (판정에는 쓰지 않음)."""

    def __init__(self):
        self.rows = {}

    def sample(self, step, t, q, target, tcp):
        self.rows.setdefault(step, []).append((t, np.array(q), np.array(target), np.array(tcp)))

    def summary(self, step, max_step):
        rows = self.rows.get(step, [])
        if len(rows) < 8:
            return None
        t = np.array([r[0] for r in rows])
        q = np.array([r[1] for r in rows])
        tg = np.array([r[2] for r in rows])
        tcp = np.array([r[3] for r in rows])
        dt = float(np.median(np.diff(t))) or 1 / 60
        dtg = np.diff(tg, axis=0)
        dq = np.diff(q, axis=0)
        dur = t[-1] - t[0]

        def reversals(d, eps):
            s = np.sign(np.where(np.abs(d) > eps, d, 0))
            n = 0
            for j in range(s.shape[1]):
                nz = s[:, j][s[:, j] != 0]
                n += int(np.sum(nz[1:] != nz[:-1])) if len(nz) > 1 else 0
            return n

        k = max(3, int(0.25 / dt))                       # 0.25 s 이동평균을 뺀 고주파 성분
        ker = np.ones(k) / k
        hp = np.column_stack([tcp[:, i] - np.convolve(tcp[:, i], ker, mode='same') for i in range(3)])[k:-k]
        out = {
            'seconds': round(float(dur), 2), 'ticks': len(rows),
            'target_step_mean_rad': round(float(np.abs(dtg).mean()), 5), 'target_step_max_rad': round(float(np.abs(dtg).max()), 5),
            'target_saturated_fraction': round(float(np.mean(np.abs(dtg) > 0.98 * max_step)), 3),
            'target_reversals_per_s': round(reversals(dtg, 1e-5) / dur, 2),
            'joint_velocity_reversals_per_s': round(reversals(dq, 2e-5) / dur, 2),
            'track_err_deg_rms': round(float(np.degrees(np.sqrt(np.mean((q - tg) ** 2)))), 3),
            'track_err_deg_max': round(float(np.degrees(np.abs(q - tg).max())), 3),
            'tcp_highpass_rms_mm': round(float(np.sqrt(np.mean(hp ** 2)) * 1000), 3) if len(hp) else None,
            'tcp_highpass_max_mm': round(float(np.abs(hp).max() * 1000), 3) if len(hp) else None,
        }
        if len(hp) > 16:                                  # 지배 주파수 (Hz)
            spec = np.abs(np.fft.rfft(hp - hp.mean(0), axis=0)).sum(1)
            f = np.fft.rfftfreq(len(hp), dt)
            out['tcp_highpass_dominant_hz'] = round(float(f[1:][np.argmax(spec[1:])]), 2)
        return out


def mimic_spec(stage, robot_prim):
    """mimic 관절 목록: (이름, 기준 관절 이름, gearing, offset). PhysX 관계식 q + gearing·q_ref + offset = 0."""
    from pxr import PhysxSchema
    out = []
    for prim in stage.GetPrimAtPath(f'{robot_prim}/joints').GetChildren():
        mimic = PhysxSchema.PhysxMimicJointAPI(prim, 'rotX')
        refs = mimic.GetReferenceJointRel().GetTargets() if mimic else []
        if refs:
            out.append((prim.GetName(), refs[0].name, float(mimic.GetGearingAttr().Get()),
                        float(mimic.GetOffsetAttr().Get() or 0.0)))
    return out


def mimic_errors_deg(robot, spec):
    """mimic 관계식에서 벗어난 각도 (deg). 0 이면 손가락 링크가 설계대로 따라온 것 · 크면 패드가 꺾이거나 한쪽이 덜 닫힌 것."""
    names = robot.dof_names
    q = np.degrees(robot.get_dof_positions().numpy()[0])
    return {n: round(float(q[names.index(n)] + g * q[names.index(r)] + off), 2)
            for n, r, g, off in spec if n in names and r in names}


class PhysTrace:
    """[진단] 물리 스텝(240 Hz)마다 팔 관절 각도를 모은다. 60 Hz 렌더 샘플로는 보이지 않는 30 Hz 근처 진동까지 본다."""

    def __init__(self):
        self.rows = {}

    def sample(self, step, t, q):
        self.rows.setdefault(step, []).append((t, np.array(q)))

    def summary(self, step):
        rows = self.rows.get(step, [])
        if len(rows) < 32:
            return None
        t = np.array([r[0] for r in rows])
        q = np.degrees(np.array([r[1] for r in rows]))
        dt = float(np.median(np.diff(t))) or 1 / 240
        k = max(3, int(0.1 / dt))                         # 0.1 s 이동평균을 뺀 고주파 성분 (10 Hz 이상)
        ker = np.ones(k) / k
        hp = np.column_stack([q[:, i] - np.convolve(q[:, i], ker, mode='same') for i in range(q.shape[1])])[k:-k]
        dq = np.diff(q, axis=0)
        s = np.sign(np.where(np.abs(dq) > 1e-4, dq, 0))
        rev = sum(int(np.sum(nz[1:] != nz[:-1])) for nz in (s[:, j][s[:, j] != 0] for j in range(s.shape[1])) if len(nz) > 1)
        out = {'samples': len(rows), 'dt': round(dt, 5),
               'joint_hp_rms_deg': round(float(np.sqrt(np.mean(hp ** 2))), 4) if len(hp) else None,
               'joint_hp_max_deg': round(float(np.abs(hp).max()), 4) if len(hp) else None,
               'joint_velocity_reversals_per_s': round(rev / max(t[-1] - t[0], 1e-6), 2)}
        if len(hp) > 16:
            spec = np.abs(np.fft.rfft(hp - hp.mean(0), axis=0)).sum(1)
            f = np.fft.rfftfreq(len(hp), dt)
            out['joint_hp_dominant_hz'] = round(float(f[1:][np.argmax(spec[1:])]), 2)
        return out


def pad_penetration(stage, robot_prim, item_path):
    """패드 충돌 상자(Cube · size×scale) 와 물체 '보이는 메시' 의 겹침 · 두 패드 안쪽 면 사이 간격.

    물체 충돌은 convexDecomposition 근사라 보이는 메시와 다를 수 있다 → 보이는 메시 꼭짓점이 패드 상자 안에 들어가면
    화면상 '통과' 로 보인다. 반환: {'L': {'points_inside', 'max_depth_mm'}, 'R': {...}, 'pad_face_gap_mm'}"""
    from pxr import Gf, Usd, UsdGeom
    t = Usd.TimeCode.Default()
    boxes = {}
    for side, key in (('left', 'L'), ('right', 'R')):
        prim = stage.GetPrimAtPath(f'{robot_prim}/gripper_{side}_inner_finger_pad/collisions/mesh_0/box')
        if not prim.IsValid():
            return {'error': f'{side} pad collider 없음'}
        size = float(UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0)
        m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(t)
        boxes[key] = (m, size)
    pts = []
    for p in Usd.PrimRange(stage.GetPrimAtPath(item_path)):
        if p.IsA(UsdGeom.Mesh):
            m = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(t)
            pts += [m.Transform(Gf.Vec3d(*v)) for v in (UsdGeom.Mesh(p).GetPointsAttr().Get() or [])]
    out = {}
    for key, (m, size) in boxes.items():
        inv = m.GetInverse()
        axes = [Gf.Vec3d(m.TransformDir(Gf.Vec3d(*e))).GetLength() * size for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
        n, depth = 0, 0.0
        for w in pts:
            c = inv.Transform(w) / size
            if all(abs(c[i]) < 0.5 for i in range(3)):
                n += 1
                depth = max(depth, min((0.5 - abs(c[i])) * axes[i] for i in range(3)))
        out[key] = {'points_inside': n, 'max_depth_mm': round(depth * 1000, 2), 'box_mm': [round(a * 1000, 1) for a in axes]}
    (mL, sL), (mR, sR) = boxes['L'], boxes['R']
    cL, cR = mL.ExtractTranslation(), mR.ExtractTranslation()
    d = cR - cL
    nrm = d.GetNormalized()
    # 닫힘 방향(두 패드 중심을 잇는 축)으로 본 상자의 반폭 = 지지함수 Σ|축·n|/2 (패드가 기울면 커진다)
    def half_along(m, s):
        return sum(abs(Gf.Dot(Gf.Vec3d(m.TransformDir(Gf.Vec3d(*e))), nrm)) for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))) * s / 2
    out['pad_center_dist_mm'] = round(d.GetLength() * 1000, 2)
    out['pad_face_gap_mm'] = round((d.GetLength() - half_along(mL, sL) - half_along(mR, sR)) * 1000, 2)
    return out


def collision_width_probe(item_path, x_local, z_values, y_reach=0.08):
    """PhysX raycast 로 물체 '충돌 형상' 의 폭을 잰다 (로컬 x = x_local 단면 · 닫힘 방향 = 로컬 y).

    양쪽(±y)에서 중심 쪽으로 쏴서 물체 충돌에 처음 맞는 로컬 y 를 구한다. 보이는 메시 폭과 다르면 충돌 근사가 메시와 다른 것."""
    import carb
    from omni.physx import get_physx_scene_query_interface
    from arm_link import q_rot
    sq = get_physx_scene_query_interface()
    pos, rot = world_pose(item_path)
    rows = []
    for z in z_values:
        hit_y = {}
        for sign in (1.0, -1.0):
            o_local = np.array([x_local, sign * y_reach, z])
            origin = pos + q_rot(rot, o_local)
            d = q_rot(rot, np.array([0.0, -sign, 0.0]))
            h = sq.raycast_closest(carb.Float3(*origin), carb.Float3(*d), 2 * y_reach)
            if h['hit'] and str(h.get('collision', '')).startswith(item_path):
                hit_y['+y' if sign > 0 else '-y'] = round((sign * y_reach - sign * h['distance']) * 1000, 2)
            else:
                hit_y['+y' if sign > 0 else '-y'] = None if not h['hit'] else f"other:{h.get('collision')}"
        w = (hit_y['+y'] - hit_y['-y']) if all(isinstance(v, float) for v in hit_y.values()) else None
        rows.append({'z_mm': round(z * 1000, 1), 'hit_y_mm': hit_y, 'collision_width_mm': None if w is None else round(w, 2)})
    return rows
