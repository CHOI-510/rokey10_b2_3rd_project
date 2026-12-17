"""Simulation-time walking routine for the service-area worker."""
import math

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSkel, Vt


def restore_tablet_pose(stage, config):
    """Apply the source pose locally without moving the V2 workers or editing the base USD."""
    animation = UsdSkel.Animation.Get(stage, config['animation'])
    if not animation:
        raise ValueError(f"Missing tablet animation: {config['animation']}")
    rotations = animation.GetRotationsAttr().Get()
    joints = list(animation.GetJointsAttr().Get())
    props = [stage.GetPrimAtPath(path).GetAttribute('xformOp:translate') for path in config['props']]
    if not all(props):
        raise ValueError('Missing tablet translate attribute')
    for name, quat in config['hand_quat_wxyz'].items():
        index = next(i for i, joint in enumerate(joints) if str(joint).endswith('/' + name))
        rotations[index] = Gf.Quatf(quat[0], Gf.Vec3f(*quat[1:])).GetNormalized()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        animation.GetRotationsAttr().Set(rotations)
        for prop in props:
            prop.Set(Gf.Vec3d(*config['local_xyz_m']))


def ensure_person_obstacle(stage, person_path):
    """Keep the existing worker footprint independent of walking and rendering."""
    person = stage.GetPrimAtPath(person_path)
    if not person or not person.IsActive():
        return
    if any(prim.HasAPI(UsdPhysics.CollisionAPI) and
           UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
           for prim in Usd.PrimRange(person)):
        return
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        capsule = UsdGeom.Capsule.Define(stage, person_path + '/WalkingObstacleCollider')
        capsule.CreateAxisAttr().Set(UsdGeom.Tokens.z)
        capsule.CreateRadiusAttr().Set(0.28)
        capsule.CreateHeightAttr().Set(0.96)
        capsule.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.78))
        UsdGeom.Imageable(capsule.GetPrim()).MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(capsule.GetPrim())
        body = UsdPhysics.RigidBodyAPI.Apply(capsule.GetPrim())
        body.CreateKinematicEnabledAttr().Set(True)
        body.CreateRigidBodyEnabledAttr().Set(True)


class WorkerWalkRunner:
    """Move Worker1 between its station and the tool table while cars are idle."""

    SKELETON_PATH = (
        '/World/Worker1/Operator/ManRoot/male_adult_construction_01/'
        'male_adult_construction_01/male_adult_construction_01'
    )
    TABLET_POSE_PATH = '/World/OperatorMotions/TabletTyping_People01'
    ANIMATION_PATH = '/World/OperatorMotions/Worker1Walk'

    def __init__(self, stage, config):
        self.stage = stage
        self.config = config
        self.root = stage.GetPrimAtPath(config.get('prim', '/World/Worker1'))
        self.enabled = bool(config.get('enabled', True) and self.root and self.root.IsValid())
        if not self.enabled:
            print('[worker] Worker1 walking disabled: worker prim not found or disabled', flush=True)
            return

        translate_attr = self.root.GetAttribute('xformOp:translate')
        initial = translate_attr.Get() if translate_attr else None
        if initial is None:
            raise RuntimeError('[worker] Worker1 requires xformOp:translate')
        self.home = (float(initial[0]), float(initial[1]))
        waypoint = config.get('waypoint', [3.0, 2.6])
        table_front = config.get('table_front', [5.68, -7.2])
        self.route = [self.home, tuple(map(float, waypoint)), tuple(map(float, table_front)),
                      tuple(map(float, waypoint)), self.home]
        self.speed = max(0.1, float(config.get('speed_mps', 0.75)))
        self.pause = max(0.0, float(config.get('endpoint_pause_s', 1.0)))
        self.vehicle_ids = set(config.get('vehicle_ids', ('car_1', 'car_2')))
        self.segment_lengths = [math.dist(a, b) for a, b in zip(self.route, self.route[1:])]
        self.walk_time = sum(self.segment_lengths) / self.speed
        self.cycle_time = self.walk_time + 2.0 * self.pause
        self.epoch = None
        self.last_sim_time = None
        self.was_busy = False
        self.last_position = self.home
        yaw_attr = self.root.GetAttribute('xformOp:rotateZ')
        euler_attr = self.root.GetAttribute('xformOp:rotateXYZ')
        self.home_yaw = float(yaw_attr.Get()) if yaw_attr else (
            float(euler_attr.Get()[2]) if euler_attr else 0.0)

        self._setup_animation()
        print('[worker] Worker1 walk routine ready: station → tray/rack gap → ToolTable', flush=True)

    def _setup_animation(self):
        skeleton_prim = self.stage.GetPrimAtPath(self.SKELETON_PATH)
        if not skeleton_prim or not skeleton_prim.IsValid():
            raise RuntimeError(f'[worker] skeleton not found: {self.SKELETON_PATH}')
        skeleton = UsdSkel.Skeleton(skeleton_prim)
        self.joints = list(skeleton.GetJointsAttr().Get() or [])
        rest = skeleton.GetRestTransformsAttr().Get()
        if not self.joints or len(rest) != len(self.joints):
            raise RuntimeError('[worker] Worker1 skeleton has no matching rest-pose data')
        translations, rotations, scales = UsdSkel.DecomposeTransforms(rest)
        self.base_translations = list(translations)
        self.base_rotations = list(rotations)
        self.base_scales = list(scales)
        self.joint_index = {str(name): index for index, name in enumerate(self.joints)}

        # Preserve the existing comfortable tablet-holding pose for the upper body.
        tablet = UsdSkel.Animation.Get(self.stage, self.TABLET_POSE_PATH)
        if tablet:
            pose_joints = list(tablet.GetJointsAttr().Get() or [])
            pose_translations = tablet.GetTranslationsAttr().Get() or []
            pose_rotations = tablet.GetRotationsAttr().Get() or []
            pose_scales = tablet.GetScalesAttr().Get() or []
            for i, name in enumerate(pose_joints):
                j = self.joint_index.get(str(name))
                if j is None:
                    continue
                if i < len(pose_translations):
                    self.base_translations[j] = pose_translations[i]
                if i < len(pose_rotations):
                    self.base_rotations[j] = pose_rotations[i]
                if i < len(pose_scales):
                    self.base_scales[j] = pose_scales[i]

        animation = UsdSkel.Animation.Define(self.stage, self.ANIMATION_PATH)
        animation.CreateJointsAttr().Set(Vt.TokenArray(self.joints))
        animation.CreateTranslationsAttr().Set(Vt.Vec3fArray(self.base_translations))
        animation.CreateRotationsAttr().Set(Vt.QuatfArray(self.base_rotations))
        animation.CreateScalesAttr().Set(Vt.Vec3hArray(self.base_scales))
        binding = UsdSkel.BindingAPI.Apply(skeleton_prim)
        binding.CreateAnimationSourceRel().SetTargets([Sdf.Path(self.ANIMATION_PATH)])
        self.animation = animation
        self._set_gait(0.0, walking=False)

    def _write_root(self, position, yaw_deg):
        attrs = {a.GetName(): a for a in self.root.GetAttributes()}
        translate = attrs.get('xformOp:translate')
        if translate:
            translate.Set(Gf.Vec3d(position[0], position[1], 0.0))
        yaw = attrs.get('xformOp:rotateZ')
        if yaw:
            yaw.Set(float(yaw_deg))
        self.last_position = position

    @staticmethod
    def _rotated(base, axis, degrees):
        half = math.radians(degrees) * 0.5
        scale = math.sin(half)
        delta = Gf.Quatf(math.cos(half), Gf.Vec3f(axis[0] * scale,
                                                 axis[1] * scale,
                                                 axis[2] * scale))
        return base * delta

    def _set_gait(self, phase, walking):
        rotations = list(self.base_rotations)
        if walking:
            stride = math.sin(phase)
            knee_left = max(0.0, -stride)
            knee_right = max(0.0, stride)
            values = {
                'RL_BoneRoot/Hip/Pelvis/L_Thigh': 25.0 * stride,
                'RL_BoneRoot/Hip/Pelvis/R_Thigh': -25.0 * stride,
                'RL_BoneRoot/Hip/Pelvis/L_Thigh/L_Calf': 28.0 * knee_left,
                'RL_BoneRoot/Hip/Pelvis/R_Thigh/R_Calf': 28.0 * knee_right,
                'RL_BoneRoot/Hip/Pelvis/L_Thigh/L_Calf/L_Foot': -12.0 * stride,
                'RL_BoneRoot/Hip/Pelvis/R_Thigh/R_Calf/R_Foot': 12.0 * stride,
            }
            for name, degrees in values.items():
                index = self.joint_index.get(name)
                if index is not None:
                    rotations[index] = self._rotated(rotations[index], (1.0, 0.0, 0.0), degrees)
        self.animation.GetRotationsAttr().Set(Vt.QuatfArray(rotations))

    def _set_pose(self, position, yaw, phase, walking):
        self._write_root(position, yaw)
        self._set_gait(phase, walking)

    def step(self, sim_time, vehicle_busy):
        if not self.enabled or sim_time is None:
            return
        if self.last_sim_time is not None and sim_time < self.last_sim_time:
            self.epoch = sim_time
        self.last_sim_time = sim_time
        if vehicle_busy:
            # Car ingress/egress takes priority: return to the worker's own station and stand.
            self.epoch = None
            self.was_busy = True
            self._set_pose(self.home, self.home_yaw, 0.0, walking=False)
            return
        if self.was_busy or self.epoch is None:
            self.epoch = sim_time
            self.was_busy = False
            self._set_pose(self.home, self.home_yaw, 0.0, walking=False)
            return

        elapsed = max(0.0, sim_time - self.epoch)
        cycle = elapsed % self.cycle_time
        # Pause at the table front and at the home station.
        if cycle < self.pause:
            self._set_pose(self.home, self.home_yaw, 0.0, walking=False)
            return
        t = cycle - self.pause
        endpoint_time = sum(self.segment_lengths[:2]) / self.speed
        if endpoint_time <= t < endpoint_time + self.pause:
            self._set_pose(self.route[2], self.home_yaw, 0.0, walking=False)
            return
        if t >= endpoint_time + self.pause:
            t -= self.pause
        distance = t * self.speed
        phase = (t % 1.15) * math.tau / 1.15
        for index, length in enumerate(self.segment_lengths):
            if distance <= length or index == len(self.segment_lengths) - 1:
                fraction = min(1.0, distance / max(length, 1e-6))
                a, b = self.route[index], self.route[index + 1]
                position = (a[0] + (b[0] - a[0]) * fraction,
                            a[1] + (b[1] - a[1]) * fraction)
                # Worker1's source asset faces opposite the route's forward vector.
                yaw = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) + 180.0
                self._set_pose(position, yaw, phase, walking=True)
                return
            distance -= length
