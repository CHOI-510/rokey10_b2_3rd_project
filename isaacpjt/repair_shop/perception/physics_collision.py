"""Configure and measure real PhysX collisions in the grasp experiment's session layer."""

from collections import defaultdict
from math import sqrt

from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics


FLOOR = '/World/Floor'
TRAY = '/World/items/place_tray'
TOOL_PREFIXES = ('ur_', 'gripper_', 'd455_')


def _within(path, root):
    return path == root or path.startswith(root + '/')


def _relative_matrix(cache, prim, body):
    return cache.GetLocalToWorldTransform(prim) * cache.GetLocalToWorldTransform(body).GetInverse()


def _collider_box(stage, path, transform):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(2.0)
    cube.AddTransformOp().Set(transform)
    cube.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr(True)
    api = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
    api.CreateContactOffsetAttr(0.002)
    api.CreateRestOffsetAttr(0.0)
    return cube.GetPrim()


def _camera_colliders(stage, robot):
    cache = UsdGeom.XformCache()
    mount = stage.GetPrimAtPath(f'{robot}/d455_mount_link')
    bracket = stage.GetPrimAtPath(f'{robot}/d455_bracket_link')
    case = stage.GetPrimAtPath(f'{mount.GetPath()}/WristD455/RSD455/Visual')
    if not case or not bracket or not mount.HasAPI(UsdPhysics.RigidBodyAPI):
        raise ValueError('Expected the wrist D455 housing and bracket on the front-arm robot')

    points = []
    for child in case.GetChildren():
        mesh = UsdGeom.Mesh(child)
        if mesh:
            transform = _relative_matrix(cache, child, mount)
            points.extend(transform.Transform(Gf.Vec3d(*p)) for p in mesh.GetPointsAttr().Get())
    if not points:
        raise ValueError('The wrist camera model contains no housing mesh')
    lo = Gf.Vec3d(*(min(p[i] for p in points) for i in range(3)))
    hi = Gf.Vec3d(*(max(p[i] for p in points) for i in range(3)))
    transform = Gf.Matrix4d().SetScale((hi - lo) / 2).SetTranslateOnly((lo + hi) / 2)
    housing = _collider_box(stage, f'{mount.GetPath()}/GraspHousingCollision', transform)

    # The original single bracket box omits the mounting plates at both ends.
    # Reuse each rendered plate's exact orientation and dimensions.
    plates = []
    source = stage.GetPrimAtPath(f'{bracket.GetPath()}/visuals')
    for prim in Usd.PrimRange(source, Usd.TraverseInstanceProxies()):
        cube = UsdGeom.Cube(prim)
        if cube:
            scale = Gf.Matrix4d().SetScale(cube.GetSizeAttr().Get() / 2)
            path = f'{bracket.GetPath()}/GraspBracketCollision_{len(plates)}'
            plates.append(_collider_box(stage, path, scale * _relative_matrix(cache, prim, bracket)))
    if len(plates) != 3:
        raise ValueError(f'Expected three wrist bracket plates, found {len(plates)}')
    legacy = stage.GetPrimAtPath(f'{bracket.GetPath()}/collisions')
    if legacy:
        legacy.SetActive(False)
    return housing, plates, list(hi - lo)


def _filter_assembly_interfaces(stage, robot_path):
    """Filter only the overlapping interfaces in the supplied Ridgeback/2F-140 assembly."""
    pairs = [
        ('chassis_link', 'top_link'),
        ('top_link', 'ur_base_link_inertia'),
        ('ur_wrist_3_link', 'gripper_ur_to_robotiq_link'),
        ('gripper_ur_to_robotiq_link', 'gripper_robotiq_140_base_link'),
        ('gripper_ur_to_robotiq_link', 'd455_bracket_link/GraspBracketCollision_0'),
    ]
    for side in ('left', 'right'):
        g = f'gripper_{side}_'
        # The imported parallel linkage uses mimic constraints at its intra-finger
        # interfaces. Convex hulls bridge the pockets its nested parts run through.
        for link in ('inner_finger', 'inner_finger_pad', 'outer_finger', 'outer_knuckle'):
            pairs.append((g + 'inner_knuckle', g + link))
    # The roller mesh hulls interleave around each wheel and the original single
    # chassis hull fills its wheel wells. Keep wheel–floor and arm–roller active.
    for wheel in ('front_left', 'front_right', 'rear_left', 'rear_right'):
        rollers = [f'Rollers/{wheel}_wheel_{i:02d}' for i in range(12)]
        pairs.extend(('chassis_link', roller) for roller in rollers)
        pairs.extend((roller, rollers[(i + 1) % len(rollers)]) for i, roller in enumerate(rollers))
    for a, b in pairs:
        source = stage.GetPrimAtPath(f'{robot_path}/{a}')
        target = stage.GetPrimAtPath(f'{robot_path}/{b}')
        if not source or not target:
            raise ValueError(f'Missing robot mounting interface: {a}, {b}')
        UsdPhysics.FilteredPairsAPI.Apply(source).CreateFilteredPairsRel().AddTarget(target.GetPath())
    return pairs


def configure_physics(stage, robot_path, item_path):
    """Enable self collision and fill the wrist geometry missing from the authored asset."""
    robot = stage.GetPrimAtPath(robot_path)
    item = stage.GetPrimAtPath(item_path)
    floor = UsdPhysics.CollisionAPI(stage.GetPrimAtPath(FLOOR))
    if not floor or not floor.GetCollisionEnabledAttr().Get():
        raise ValueError('The garage floor is missing an enabled physics collider')
    roots = [p for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(roots) != 1:
        raise ValueError(f'Expected one articulation root, found {len(roots)}')
    if not item.HasAPI(UsdPhysics.RigidBodyAPI):
        raise ValueError('The pickup object must be a dynamic rigid body')
    scene = stage.GetPrimAtPath('/World/PhysicsScene')
    if not scene.IsA(UsdPhysics.Scene):
        raise ValueError('Missing garage physics scene')

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        root = PhysxSchema.PhysxArticulationAPI.Apply(roots[0])
        root.CreateEnabledSelfCollisionsAttr().Set(True)
        housing, plates, housing_size = _camera_colliders(stage, robot_path)
        interfaces = _filter_assembly_interfaces(stage, robot_path)
        PhysxSchema.PhysxSceneAPI.Apply(scene).CreateEnableCCDAttr().Set(True)
        item_body = PhysxSchema.PhysxRigidBodyAPI.Apply(item)
        item_body.CreateDisableGravityAttr().Set(False)
        item_body.CreateEnableCCDAttr().Set(True)
        monitored = []
        for body in Usd.PrimRange(robot):
            if not body.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            name = body.GetName()
            if name.startswith(TOOL_PREFIXES):
                rb = PhysxSchema.PhysxRigidBodyAPI.Apply(body)
                rb.CreateEnableSpeculativeCCDAttr().Set(True)
            PhysxSchema.PhysxContactReportAPI.Apply(body).CreateThresholdAttr().Set(0.0)
            monitored.append(str(body.GetPath()))
        PhysxSchema.PhysxContactReportAPI.Apply(item).CreateThresholdAttr().Set(0.0)
    return {
        'articulation_root': str(roots[0].GetPath()),
        'self_collision': root.GetEnabledSelfCollisionsAttr().Get(),
        'floor_collider': FLOOR,
        'item_swept_ccd': item_body.GetEnableCCDAttr().Get(),
        'housing_box': str(housing.GetPath()),
        'housing_size_m': housing_size,
        'bracket_boxes': [str(p.GetPath()) for p in plates],
        'mounting_interface_filters': interfaces,
        'robot_monitored_bodies': monitored,
    }


class CollisionAudit:
    """Collect every reported unintended contact, with collider paths and exact stage."""

    PERMITTED = {'grasp_contact', 'wheel_support', 'pickup_support', 'tray_support', 'calibration_pad_contact'}
    PICKUP = {
        'init', 'settle', 'home', 'open', 'sweep', 'reopen', 'observe', 'capture',
        'capture_coarse', 'observe_refine', 'observe_side', 'capture_side', 'view_back',
        'view_top', 'fixed_target', 'above', 'pre', 'down', 'close', 'squeeze', 'probe',
        'edge_open', 'via_up', 'via_rot',
    }
    PLACEMENT = {'lower', 'release', 'retreat', 'retreat_up', 'swing_back', 'verify'}

    def __init__(self, stage, robot_path, item_path, pick_from='support', tray_path=TRAY, fixture_prefix='/World/items/fixture'):
        from omni.physx import get_physx_simulation_interface

        self.robot = robot_path
        self.item = item_path
        self.tray = tray_path
        self.fixture_prefix = fixture_prefix
        self.pick_from = pick_from
        self.step = 'init'
        self.events = defaultdict(dict)
        self.callback_errors = 0
        self.unexpected_event_count = 0
        self._subscription = get_physx_simulation_interface().subscribe_contact_report_events(self._on_contact)

    def _category(self, a, b):
        step = self.step[3:] if self.step.startswith('rt_') else self.step
        robot_a, robot_b = _within(a, self.robot), _within(b, self.robot)
        push_cycle = step.startswith(('push', 'reobserve', 'recapture'))
        if robot_a and robot_b:
            empty_close = step in ('sweep', 'reopen', 'edge_open') or push_cycle
            if empty_close and all('inner_finger_pad' in p for p in (a, b)):
                return 'calibration_pad_contact'
            return 'self'
        if robot_b:
            a, b, robot_a = b, a, True
        if robot_a:
            if _within(b, self.item):
                if 'inner_finger_pad' in a or ('push' in step and 'finger' in a):
                    return 'grasp_contact'
                return 'robot_item'
            if b == FLOOR and '/Rollers/' in a:
                return 'wheel_support'
            return 'robot_environment'
        if _within(a, self.item) or _within(b, self.item):
            other = b if _within(a, self.item) else a
            if self.pick_from == 'tray':
                if other.startswith(self.tray + '/'):
                    return 'tray_support' if (push_cycle or step in self.PICKUP) else 'payload_hit_tray'
                if other.startswith(self.fixture_prefix) and step in self.PLACEMENT:
                    return 'pickup_support'
                return 'item_environment'
            if self.pick_from == 'gripper':
                if other.startswith(self.fixture_prefix) and step in self.PLACEMENT:
                    return 'pickup_support'
                return 'item_environment'
            if other.startswith(self.fixture_prefix) and (push_cycle or step in self.PICKUP):
                return 'pickup_support'
            if other.startswith(self.tray + '/'):
                return 'tray_support' if step in self.PLACEMENT else 'payload_hit_tray'
            return 'item_environment'
        return None

    def _on_contact(self, headers, contact_data):
        try:
            for h in headers:
                a = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
                b = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
                category = self._category(a, b)
                if not category or not h.num_contact_data:
                    continue
                cs = contact_data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]
                sep = min(float(c.separation) for c in cs)
                impulse = max(sqrt(sum(float(v) ** 2 for v in c.impulse)) for c in cs)
                if impulse <= 1e-7 and sep >= 0:
                    continue
                key = (category, *sorted((a, b)))
                row = self.events[self.step].setdefault(key, {'events': 0, 'min_separation_m': sep, 'max_impulse_Ns': impulse})
                row['events'] += 1
                row['min_separation_m'] = min(row['min_separation_m'], sep)
                row['max_impulse_Ns'] = max(row['max_impulse_Ns'], impulse)
                if category not in self.PERMITTED:
                    self.unexpected_event_count += 1
        except (AttributeError, IndexError, TypeError, ValueError):
            self.callback_errors += 1

    def summary(self):
        rows = [
            {'step': step, 'category': category, 'colliders': [a, b], **row}
            for step, pairs in self.events.items()
            for (category, a, b), row in pairs.items()
        ]
        unexpected = [r for r in rows if r['category'] not in self.PERMITTED]
        return {'unexpected': unexpected, 'contacts': rows, 'callback_errors': self.callback_errors}


class FloorClearance:
    """Measure actual collision-shape minima over the static garage floor."""

    def __init__(self, stage, robot_path, item_path):
        import numpy as np

        from convex_clearance import _mesh_points, _shapes_in_frame

        self.stage = stage
        self.shapes = {}
        self.sample_count = 0
        self.minimum_m = None
        self.at = None
        cache = UsdGeom.XformCache()
        floor = stage.GetPrimAtPath(FLOOR)
        f = np.asarray(cache.GetLocalToWorldTransform(floor))
        normal = f[2, :3] / np.linalg.norm(f[2, :3])
        if not np.allclose(normal, [0, 0, 1], atol=1e-6):
            raise ValueError(f'Expected a horizontal garage floor, got {normal}')
        self.top_m = float(np.max(_mesh_points(floor) @ f[:3, 2]) + f[3, 2])
        robot = stage.GetPrimAtPath(robot_path)
        bodies = [p for p in robot.GetChildren() if p.GetName().startswith(TOOL_PREFIXES + ('chassis_link', 'top_link'))]
        bodies.extend(stage.GetPrimAtPath(path) for path in (item_path, TRAY))
        for body in bodies:
            if not body:
                continue
            for path, local in _shapes_in_frame(body, body, cache).items():
                self.shapes[path] = (body, local)
        if not any(_within(path, item_path) for path in self.shapes):
            raise ValueError('No workpiece collider for measuring floor clearance')

    def sample(self, step):
        import numpy as np

        self.sample_count += 1
        cache = UsdGeom.XformCache()
        frames = {}
        for path, (body, local) in self.shapes.items():
            name = str(body.GetPath())
            if name not in frames:
                frames[name] = np.asarray(cache.GetLocalToWorldTransform(body))
            m = frames[name]
            gap = float(np.min(local @ m[:3, 2]) + m[3, 2] - self.top_m)
            if self.minimum_m is None or gap < self.minimum_m:
                self.minimum_m = gap
                self.at = {'step': step, 'collider': path}
        return self.minimum_m

    def summary(self):
        return {
            'floor_top_world_m': self.top_m,
            'min_clearance_m': self.minimum_m,
            'minimum_at': self.at,
            'sample_count': self.sample_count,
            'colliders_monitored': len(self.shapes),
        }
