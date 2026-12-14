"""차량 리프트 설정 · 통합 장면에 배치 (PC A · isaac_python 전용) — 상엽 carlift_test.py 에서 옮김.

원본: repair_equipment/carlift_test.py (repair_world_12.11.usd 에서 Script Editor 로 리프트 1대 설정 · 상승 검증)
바뀐 점
  - configure(): 경로 하드코딩(/World/car_lift · /World/LiftSonata) → 인자로 (새 장면에서 리프트를 처음 설정할 때)
  - spawn_lift(): 통합 장면은 파일을 고치지 않고, run_sim 이 Play 전에 데모 장면의 설정 끝난 리프트(+차량)를
    Station1 · Station2 자리에 '참조로 불러온다' (장면 USD 는 바이너리라 병합 안 됨 → 세션 중에만 · 저장 안 함)
  - Station 자리의 임시 상자(LiftBase · LiftPost0/1 · Car 상자)는 끈다
  - 조인트 위치는 PhysX 강체의 실제 포즈와 조인트 앵커로 계산한다 (LiftJoint)

sim_config.yaml
  equipment:
    lift_1: {kind: lift, spawn: {station: /World/Station1, car: true}}   # 차량(Sonata)까지 올림
    lift_2: {kind: lift, spawn: {station: /World/Station2}}
"""
import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
ASSET = os.path.normpath(os.path.join(HERE, '..', '..', 'repair_equipment', 'asset'))
LIFT_USD = os.path.join(ASSET, 'car-lift.usdc')
CAR_USD = os.path.join(ASSET, 'Sonata_Maintenance_V5.usda')
DEMO_USD = os.path.normpath(os.path.join(HERE, '..', '..', 'repair_equipment', 'repair_world_12.11.usd'))
TRAVEL = 0.45                      # 리프트 최대 상승 (m) · 원본 값
GROUND_CLEARANCE = 0.008            # 차체가 바닥에 내려앉기 전 시작 여유 (m)
CAR_ROOT_Z_OFFSET = -0.232          # 차 에셋 최저점과 lift pad 상단 간 기준 오프셋 (m)
RAISED_POSITION = 0.15              # 천장 접촉 여유를 더 확보한 상승 목표 (m)
DRIVE_STIFFNESS = 3_500_000.0
DRIVE_DAMPING = 160_000.0
TRAVEL_SPEED = 0.12
PLACEHOLDERS = ('LiftBase', 'LiftPost0', 'LiftPost1')


def configure_vehicle_entry_ground(stage):
    """Replace the floor/apron collision seam with one continuous runtime collider.

    The visible environment and its source USD remain untouched. The original
    colliders are disabled only in the stage session layer, then a single
    invisible static cube is authored over their combined bounds.
    """
    from pxr import Usd, UsdGeom, UsdPhysics

    ground_path = Sdf.Path('/World/VehicleGroundContinuous')
    if stage.GetPrimAtPath(ground_path):
        return str(ground_path)

    floor_path = Sdf.Path('/World/Floor')
    apron_path = Sdf.Path('/World/ExteriorApron')
    floor = stage.GetPrimAtPath(floor_path)
    apron = stage.GetPrimAtPath(apron_path)
    if not floor or not apron:
        raise ValueError('continuous vehicle ground requires /World/Floor and /World/ExteriorApron')

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    ranges = [cache.ComputeWorldBound(prim).ComputeAlignedRange() for prim in (floor, apron)]
    lower = Gf.Vec3d(*(min(float(r.GetMin()[i]) for r in ranges) for i in range(3)))
    upper = Gf.Vec3d(*(max(float(r.GetMax()[i]) for r in ranges) for i in range(3)))
    if abs(float(ranges[0].GetMax()[2] - ranges[1].GetMax()[2])) > 1e-4:
        raise ValueError('floor and exterior apron tops do not align')

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for prim in (floor, apron):
            collision = UsdPhysics.CollisionAPI.Apply(prim)
            collision.CreateCollisionEnabledAttr().Set(False)

        collider = UsdGeom.Cube.Define(stage, ground_path)
        collider.CreateSizeAttr(2.0)
        collider.CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        xf = UsdGeom.Xformable(collider.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set((lower + upper) * 0.5)
        xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set((upper - lower) * 0.5)
        UsdPhysics.CollisionAPI.Apply(collider.GetPrim()).CreateCollisionEnabledAttr().Set(True)
    print(f'[vehicle] continuous entry ground collider {ground_path} '
          f'bounds={tuple(round(float(v), 3) for v in lower)}..'
          f'{tuple(round(float(v), 3) for v in upper)}', flush=True)
    return str(ground_path)


def configure(stage, lift: Sdf.Path, car: Sdf.Path = None, travel: float = TRAVEL):
    """리프트 본체(고정) · 캐리지(프리즘 조인트 + drive) · 패드 충돌체 · (선택) 차량을 설정.
    lift = car-lift.usdc 안의 car_lift prim (자식: car_lift_body · car_lift_carriage). 반환 (캐리지 경로, drive)."""
    joint_path = lift.AppendChild('LiftPrismaticJoint')
    body = stage.GetPrimAtPath(lift.AppendChild('car_lift_body'))
    carriage = stage.GetPrimAtPath(lift.AppendChild('car_lift_carriage'))
    mesh = stage.GetPrimAtPath(carriage.GetPath().AppendChild('car_lift_carriage'))
    assert body and carriage and mesh, f'{lift} 아래 car_lift_body · car_lift_carriage 없음'
    if stage.GetPrimAtPath(joint_path):          # 이미 설정된 리프트 (예: repair_world_12.11.usd)
        return carriage.GetPath(), UsdPhysics.DriveAPI(stage.GetPrimAtPath(joint_path), 'linear')

    cache = UsdGeom.XformCache()
    body_world = cache.GetLocalToWorldTransform(body)
    carriage_world = cache.GetLocalToWorldTransform(carriage)
    mesh_world = cache.GetLocalToWorldTransform(mesh)
    origin = carriage_world.ExtractTranslation()

    UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
    for child in body.GetChildren():
        if child.IsA(UsdGeom.Mesh):
            UsdPhysics.CollisionAPI.Apply(child)
    UsdPhysics.RigidBodyAPI.Apply(carriage)
    UsdPhysics.MassAPI.Apply(carriage).CreateMassAttr(240.0)

    joint = UsdPhysics.PrismaticJoint.Define(stage, joint_path)
    joint.CreateBody0Rel().SetTargets([body.GetPath()])
    joint.CreateBody1Rel().SetTargets([carriage.GetPath()])
    joint.CreateCollisionEnabledAttr(False)
    for matrix, pos, rot in (
        (body_world, joint.CreateLocalPos0Attr(), joint.CreateLocalRot0Attr()),
        (carriage_world, joint.CreateLocalPos1Attr(), joint.CreateLocalRot1Attr()),
    ):
        pos.Set(Gf.Vec3f(matrix.GetInverse().Transform(origin)))
        rot.Set(Gf.Quatf(matrix.ExtractRotationQuat().GetInverse()))
    joint.CreateAxisAttr('Z')
    joint.CreateLowerLimitAttr(0.0)
    joint.CreateUpperLimitAttr(travel)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'linear')
    drive.CreateTypeAttr('force')
    drive.CreateStiffnessAttr(400000.0)
    drive.CreateDampingAttr(60000.0)
    drive.CreateMaxForceAttr(50000.0)
    drive.CreateTargetPositionAttr(0.0)
    drive.CreateTargetVelocityAttr(0.0)

    # 차량이 닿는 네 패드 윗면에 맞춘 충돌체 (원본 그대로)
    points = [mesh_world.Transform(Gf.Vec3d(p)) for p in UsdGeom.Mesh(mesh).GetPointsAttr().Get()]
    pads = []
    for x_sign, y_sign in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
        quadrant = [p for p in points
                    if (p[0] - origin[0]) * x_sign > 0 and (p[1] - origin[1]) * y_sign > 0.85]
        top = max(p[2] for p in quadrant)
        surface = [p for p in quadrant if p[2] > top - 0.0001]
        x, y = [(min(p[i] for p in surface) + max(p[i] for p in surface)) / 2 for i in (0, 1)]
        pads.append(Gf.Vec3d(x, y, top))
        pad = UsdGeom.Cylinder.Define(stage, carriage.GetPath().AppendChild(f'LiftPad{len(pads)}'))
        pad.CreateAxisAttr('Z')
        pad.CreateRadiusAttr(0.082)
        pad.CreateHeightAttr(0.04)
        pose = Gf.Matrix4d(1).SetTranslate(Gf.Vec3d(x, y, top - 0.02))
        pad.MakeMatrixXform().Set(pose * carriage_world.GetInverse())
        pad.CreateVisibilityAttr('invisible')
        UsdPhysics.CollisionAPI.Apply(pad.GetPrim())

    if car is not None:
        add_car(stage, car, pads)
    return carriage.GetPath(), drive


def add_car(stage, car: Sdf.Path, pads):
    """Sonata 를 패드 중앙 위에 한 덩어리 강체로 (원본 그대로 · 참조 경로만 절대경로)."""
    xf = UsdGeom.Xform.Define(stage, car)
    xf.GetPrim().GetReferences().AddReference(CAR_USD, '/Sonata')
    assert stage.GetPrimAtPath(car.AppendChild('Body')), f'{CAR_USD} 의 /Sonata/Body 없음'
    center = sum(pads, Gf.Vec3d(0)) / len(pads)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(center[0], center[1] + 0.04, center[2] - 0.24 + 0.008))
    xf.AddRotateZOp().Set(90.0)
    for part in Usd.PrimRange(xf.GetPrim()):
        if part != xf.GetPrim() and part.HasAPI(UsdPhysics.RigidBodyAPI):
            part.RemoveAPI(UsdPhysics.RigidBodyAPI)
            part.RemoveAPI(UsdPhysics.MassAPI)
        if part.IsA(UsdGeom.Mesh) and part.HasAPI(UsdPhysics.CollisionAPI):
            if UsdPhysics.MeshCollisionAPI(part).GetApproximationAttr().Get() == 'none':
                UsdPhysics.MeshCollisionAPI.Apply(part).CreateApproximationAttr('convexHull')
    UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
    UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr(1500.0)


def _configure_vehicle_contact(stage, car, base):
    """Keep the Sonata on the four pads with a flat underside contact surface."""
    fixed = base.AppendChild('car_lift_body')
    UsdPhysics.FilteredPairsAPI.Apply(car).CreateFilteredPairsRel().AddTarget(fixed)
    carriage = stage.GetPrimAtPath(base.AppendChild('car_lift_carriage'))
    pads = [p for p in carriage.GetChildren() if p.GetName().startswith('LiftPad')]
    if len(pads) != 4:
        raise ValueError(f'{carriage.GetPath()}: expected four lift pads')

    # The authored wheel, door and body colliders retain their external
    # contacts. Only their contacts against the lift pads use this flat proxy.
    parts = [p.GetPath() for p in Usd.PrimRange(car) if p.HasAPI(UsdPhysics.CollisionAPI)]
    cache = UsdGeom.XformCache()
    to_car = cache.GetLocalToWorldTransform(car).GetInverse()
    tops = []
    for pad in pads:
        UsdPhysics.FilteredPairsAPI.Apply(pad).CreateFilteredPairsRel().SetTargets(parts)
        top = Gf.Vec3d(0, 0, UsdGeom.Cylinder(pad).GetHeightAttr().Get() / 2)
        tops.append((cache.GetLocalToWorldTransform(pad) * to_car).Transform(top))

    mins = [min(p[i] for p in tops) for i in range(3)]
    maxs = [max(p[i] for p in tops) for i in range(3)]
    thickness, pad_margin, clearance = 0.06, 0.12, 0.008
    proxy = UsdGeom.Cube.Define(stage, car.GetPath().AppendChild('LiftUndersideCollider'))
    proxy.CreateSizeAttr(1.0)
    proxy.CreateVisibilityAttr('invisible')
    proxy.AddTranslateOp().Set(Gf.Vec3d(
        (mins[0] + maxs[0]) / 2, (mins[1] + maxs[1]) / 2,
        maxs[2] + clearance + thickness / 2,
    ))
    proxy.AddScaleOp().Set(Gf.Vec3f(maxs[0] - mins[0] + 2 * pad_margin,
                                   maxs[1] - mins[1] + 2 * pad_margin, thickness))
    UsdPhysics.CollisionAPI.Apply(proxy.GetPrim())


def _joint_coordinate(stage, joint):
    """Return authored prismatic coordinate and its world axis."""
    body_paths = [rel.GetTargets() for rel in (joint.GetBody0Rel(), joint.GetBody1Rel())]
    if any(len(paths) != 1 for paths in body_paths):
        raise ValueError(f'{joint.GetPath()}: expected one body on each joint relation')
    bodies = [stage.GetPrimAtPath(paths[0]) for paths in body_paths]
    cache = UsdGeom.XformCache()
    anchors = [cache.GetLocalToWorldTransform(body).Transform(Gf.Vec3d(pos.Get()))
               for body, pos in zip(bodies, (joint.GetLocalPos0Attr(), joint.GetLocalPos1Attr()))]
    axis_name = joint.GetAxisAttr().Get()
    axis = {'X': Gf.Vec3d(1, 0, 0), 'Y': Gf.Vec3d(0, 1, 0), 'Z': Gf.Vec3d(0, 0, 1)}[axis_name]
    frame0 = Gf.Quatd(joint.GetLocalRot0Attr().Get()).Transform(axis)
    world_axis = Gf.Transform(cache.GetLocalToWorldTransform(bodies[0])).GetRotation().TransformDir(frame0)
    world_axis.Normalize()
    return Gf.Dot(anchors[1] - anchors[0], world_axis), world_axis


def _grounded_lower_target(stage, joint):
    """Find q where the standard Sonata tire bottom sits at the stage floor."""
    q, _ = _joint_coordinate(stage, joint)
    cache = UsdGeom.XformCache()
    carriage = stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
    pads = [p for p in carriage.GetChildren() if p.GetName().startswith('LiftPad')]
    if len(pads) != 4:
        raise ValueError(f'{carriage.GetPath()}: expected four lift pads')
    pad_tops = [cache.GetLocalToWorldTransform(pad).Transform(
        Gf.Vec3d(0, 0, UsdGeom.Cylinder(pad).GetHeightAttr().Get() / 2))[2] for pad in pads]
    pad_top_at_zero = sum(pad_tops) / len(pad_tops) - q
    vehicle = Usd.Stage.Open(CAR_USD)
    if not vehicle:
        raise ValueError(f'cannot open vehicle asset: {CAR_USD}')
    car_range = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']) \
        .ComputeWorldBound(vehicle.GetDefaultPrim()).ComputeAlignedRange()
    car_bottom = car_range.GetMin()[2]
    return GROUND_CLEARANCE - pad_top_at_zero - CAR_ROOT_Z_OFFSET - car_bottom


def _driveable_lower_target(stage, joint):
    """Lower the pads to floor level so a Sonata can roll onto them."""
    q, world_axis = _joint_coordinate(stage, joint)
    if abs(world_axis[2]) < 0.9:
        raise ValueError(f'{joint.GetPath()}: driveable lift axis must be vertical')
    carriage = stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
    pads = [p for p in carriage.GetChildren() if p.GetName().startswith('LiftPad')]
    if len(pads) != 4:
        raise ValueError(f'{carriage.GetPath()}: expected four lift pads')
    cache = UsdGeom.XformCache()
    pad_tops, pad_heights = [], []
    for pad in pads:
        height = float(UsdGeom.Cylinder(pad).GetHeightAttr().Get())
        top = Gf.Vec3d(0, 0, height / 2)
        pad_tops.append((cache.GetLocalToWorldTransform(pad).Transform(top))[2])
        pad_heights.append(height)
    target_top = sum(pad_heights) / len(pad_heights) + GROUND_CLEARANCE
    current_top = sum(pad_tops) / len(pad_tops)
    return q + (target_top - current_top) / world_axis[2]


def _lower_spawn_pose(stage, joint_path, carriage_path, target_q, car_path=None):
    """Move a saved raised lift and optional car to the requested start coordinate."""
    joint = UsdPhysics.PrismaticJoint.Get(stage, joint_path)
    q, world_axis = _joint_coordinate(stage, joint)
    cache = UsdGeom.XformCache()
    delta_q = target_q - q
    if abs(delta_q) < 1e-5:
        return

    world_delta = world_axis * delta_q
    for path in (carriage_path, car_path):
        if path is None:
            continue
        prim = stage.GetPrimAtPath(path)
        parent = prim.GetParent()
        parent_world = cache.GetLocalToWorldTransform(parent)
        local_delta = parent_world.GetInverse().TransformDir(world_delta)
        UsdGeom.Xformable(prim).AddTranslateOp(UsdGeom.XformOp.PrecisionDouble,
                                                'liftSpawnCorrection').Set(local_delta)


def spawn_lift(stage, eid: str, spawn: dict):
    """통합 장면의 Station 자리에 리프트를 불러온다. Play 전에 부른다.

    상엽 데모 장면(repair_world_12.11.usd)의 /World/car_lift 를 그대로 참조한다 — 조인트 · 패드 · 축 보정이
    이미 검증된 상태라 다시 만들지 않는다. car: true 면 같은 장면의 /World/LiftSonata 도 같이 (상대 위치 유지).
    반환 {'joint': ..., 'carriage': ...} → equipment_link.LiftMotion 설정으로 그대로 씀."""
    station = Sdf.Path(spawn['station'])
    st = stage.GetPrimAtPath(station)
    assert st, f'{station} 없음'
    src = spawn.get('usd', DEMO_USD)
    root = Sdf.Path(spawn.get('prim', f'/World/Equipment/{eid}'))
    xf = UsdGeom.Xform.Define(stage, root)
    lift = UsdGeom.Xform.Define(stage, root.AppendChild('Lift'))
    lift.GetPrim().GetReferences().AddReference(src, '/World/car_lift')
    if spawn.get('car'):
        car = UsdGeom.Xform.Define(stage, root.AppendChild('Car'))
        car.GetPrim().GetReferences().AddReference(src, '/World/LiftSonata')
    placeholder = spawn.get('car_placeholder')
    if placeholder and stage.GetPrimAtPath(placeholder):
        stage.GetPrimAtPath(placeholder).SetActive(False)

    # 리프트 중심을 Station 중심에, 바닥을 z=0 에 (데모 장면 좌표 → 통합 장면 좌표)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    want = UsdGeom.Xformable(st).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    r = bbox.ComputeWorldBound(lift.GetPrim()).ComputeAlignedRange()
    c = (r.GetMin() + r.GetMax()) / 2
    xf.AddTranslateOp().Set(Gf.Vec3d(want[0] - c[0], want[1] - c[1], -r.GetMin()[2]))

    for name in PLACEHOLDERS:                    # 임시 상자 끄기 (충돌 · 겹침 방지)
        p = stage.GetPrimAtPath(station.AppendChild(name))
        if p:
            p.SetActive(False)

    base = root.AppendChild('Lift').AppendChild('car_lift')
    joint = base.AppendChild('LiftPrismaticJoint')
    assert stage.GetPrimAtPath(joint), f'{src} 의 리프트에 LiftPrismaticJoint 없음 (carlift_test.py 를 한 번 돌려 저장해야 함)'
    carriage = base.AppendChild('car_lift_carriage')
    car_path = root.AppendChild('Car') if spawn.get('car') else None
    joint_schema = UsdPhysics.PrismaticJoint.Get(stage, joint)
    lowered = (_driveable_lower_target(stage, joint_schema) if spawn.get('driveable')
               else _grounded_lower_target(stage, joint_schema))
    joint_schema.GetLowerLimitAttr().Set(lowered)
    joint_schema.GetUpperLimitAttr().Set(RAISED_POSITION)
    # Start with the lift low enough for the car tires to rest on the floor.
    _lower_spawn_pose(stage, joint, carriage, lowered, car_path)
    drive = UsdPhysics.DriveAPI(stage.GetPrimAtPath(joint), 'linear')
    drive.GetTargetPositionAttr().Set(lowered)
    drive.GetStiffnessAttr().Set(DRIVE_STIFFNESS)
    drive.GetDampingAttr().Set(DRIVE_DAMPING)
    if spawn.get('car'):
        _configure_vehicle_contact(stage, stage.GetPrimAtPath(car_path), base)
    return {
        'joint': str(joint),
        'carriage': str(base.AppendChild('car_lift_carriage')),
        'heights': {'lowered': lowered, 'raised': RAISED_POSITION},
        'travel_speed': TRAVEL_SPEED,
    }


class LiftJoint:
    """Read a prismatic joint from its two live PhysX body poses."""

    def __init__(self, stage, joint_path, carriage_path):
        self.path = joint_path
        joint = UsdPhysics.PrismaticJoint.Get(stage, joint_path)
        if not joint or not joint.GetJointEnabledAttr().Get():
            raise ValueError(f'{joint_path}: enabled prismatic joint required')
        self.drive = UsdPhysics.DriveAPI(joint.GetPrim(), 'linear')
        if not self.drive:
            raise ValueError(f'{joint_path}: linear drive missing')
        self.lower = joint.GetLowerLimitAttr().Get()
        self.upper = joint.GetUpperLimitAttr().Get()
        self.frames = []
        cache = UsdGeom.XformCache()
        for rel, pos, rotation in (
            (joint.GetBody0Rel(), joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()),
            (joint.GetBody1Rel(), joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()),
        ):
            targets = rel.GetTargets()
            if len(targets) != 1:
                raise ValueError(f'{joint_path}: {rel.GetName()} requires one rigid body')
            prim = stage.GetPrimAtPath(targets[0])
            if not prim or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                raise ValueError(f'{joint_path}: invalid rigid body {targets[0]}')
            scale = Gf.Transform(cache.GetLocalToWorldTransform(prim)).GetScale()
            if not Gf.IsClose(scale, Gf.Vec3d(1), 1e-5):
                raise ValueError(f'{joint_path}: unsupported rigid body scale {scale}')
            self.frames.append((str(targets[0]), Gf.Vec3d(pos.Get()), Gf.Quatd(rotation.Get())))
        if self.frames[1][0] != carriage_path:
            raise ValueError(f'{joint_path}: body1 does not match carriage {carriage_path}')
        axis = {'X': Gf.Vec3d(1, 0, 0), 'Y': Gf.Vec3d(0, 1, 0), 'Z': Gf.Vec3d(0, 0, 1)}
        self.axis = self.frames[0][2].Transform(axis[joint.GetAxisAttr().Get()])

    def position(self):
        from omni.physx import get_physx_interface

        physics = get_physx_interface()
        anchors = []
        for path, local_pos, _ in self.frames:
            pose = physics.get_rigidbody_transformation(path)
            if not pose or not pose.get('ret_val'):
                raise RuntimeError(f'{path}: PhysX rigid body pose unavailable')
            x, y, z, w = pose['rotation']
            rotation = Gf.Quatd(w, Gf.Vec3d(x, y, z))
            anchors.append(Gf.Vec3d(*pose['position']) + rotation.Transform(local_pos))
            if len(anchors) == 1:
                axis = rotation.Transform(self.axis)
        return float(Gf.Dot(anchors[1] - anchors[0], axis))

    def set_target(self, target):
        if not self.drive.GetTargetPositionAttr().Set(float(target)):
            raise RuntimeError(f'{self.path}: could not set linear drive target {target}')
