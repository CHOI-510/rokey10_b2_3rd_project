"""Bridge the #40 frame-driven grasp runner to one running Isaac world."""
import importlib.util
import json
import math
import time
from pathlib import Path
from uuid import uuid4

import numpy as np

from arm_link import q_inv, q_mul, q_rot, robot_base_path, world_pose, yaw_quat

HERE = Path(__file__).resolve().parent


def _isolated_module(path, namespace):
    # The standalone runner and its motion helpers own module-level options.
    # Each robot needs its own options, paths, and planning geometry.
    spec = importlib.util.spec_from_file_location(f'{path.stem}_{namespace}', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class PerceptionBackend:
    def __init__(self, world, robot, cfg, app, case, locations, output):
        self.world, self.robot, self.cfg, self.case = world, robot, cfg, case
        self.output = output / robot['name']
        self.pg = pg = _isolated_module(HERE / 'perception/perception_grasp.py', robot['name'])
        pg.gs = _isolated_module(HERE / 'grasp_standalone.py', robot['name'])
        pg.log = lambda message: pg.gs.log(f'[{robot["name"]}] {message}')
        ns = '/World/PhysicalGrasp/' + robot['name']
        pg.ITEM_PATH, pg.FIX_PREFIX = f'{ns}/item', f'{ns}/fixture'
        pg.TRAY_PATH, pg.TRAY_JOINT = f'{ns}/place_tray', f'{ns}/place_tray_mount'
        pg.CAM_PRIM = pg.CAM_PRIM.replace('/World/robot1', robot['prim'], 1)
        pg.configure([
            '--item', case['profile'], '--mode', 'perception', '--tray-mount', 'base',
            '--support', 'flat', '--support-height', '0.80', '--arm-raise', '0.25',
            '--pad-model', 'rubber', '--pad-cap', 'taper', '--cap-layer', '0.002',
            '--cap-taper', '0.003', '--mimic-freq', '25000', '--mimic-damping', '0.7',
            '--obs-joint', '--swing-speed', '0.2', '--transport-speed', '0.1',
            '--empty-speed', '1.5', '--no-finger-sweep',
            '--flat-rect', *map(str, case['surface_rect']), '--out', str(self.output),
            *case['grasp_args'],
        ], runtime_app=app)
        # These are fixed docking targets from the exact same YAML used by control.
        self.docks = {key: locations[case[key]] for key in ('source', 'destination')}
        self.base_path = robot_base_path(robot)
        self.onboard = False
        self.support = 'source'

    def _dock_pose(self, key):
        d = self.docks[key]
        a = d['yaw'] / 2
        return np.array([d['x'], d['y'], 0.]), np.array([math.cos(a), 0., 0., math.sin(a)])

    def prepare(self):
        from physics_collision import configure_physics

        pg = self.pg
        st = pg.stage()
        base = world_pose(self.base_path)
        if not st.GetPrimAtPath(pg.CAM_PRIM).IsA(pg.UsdGeom.Camera):
            raise ValueError(f'missing wrist camera for {self.robot["name"]}: {pg.CAM_PRIM}')
        item_asset = Path(pg.ITEMS[pg.own.item]['usd'])
        if not item_asset.is_file():
            raise FileNotFoundError(item_asset)
        with pg.Usd.EditContext(st, st.GetSessionLayer()):
            pg.gs.override_arm_gains(self.robot['prim'])
            pg.raise_arm_mount(st, self.robot['prim'], pg.own.arm_raise)
            pg.deinstance_link_visuals(st, self.robot['prim'])
            pg.apply_rubber_pads(st, self.robot['prim'])
            pg.attach_rubber_caps(st, self.robot['prim'])
            joints = self.robot['prim'] + '/joints'
            finger = st.GetPrimAtPath(joints + '/gripper_finger_joint')
            finger.GetAttribute('drive:angular:physics:stiffness').Set(pg.own.finger_stiffness)
            finger.GetAttribute('drive:angular:physics:maxForce').Set(pg.own.finger_force_limit)
            for name in pg.grasp_diag.mimic_report(st, self.robot['prim']):
                jp = st.GetPrimAtPath(f'{joints}/{name}')
                jp.GetAttribute(pg.grasp_diag.MIMIC_ATTR).Set(float(pg.gs.args.mimic_freq))
                jp.GetAttribute('physxMimicJoint:rotX:dampingRatio').Set(pg.own.mimic_damping)
            src = self._dock_pose('source')
            q = q_mul(src[1], self.cfg['arm']['grasp_quat'])
            self.placement, _ = pg.place_scene(self.robot, src, q, tray_base=base)
            dst = self._dock_pose('destination')
            f0, f1, l0, l1 = pg.own.flat_rect
            height = pg.own.support_height
            center = pg.base_to_world(dst, (f0 + f1) / 2, (l0 + l1) / 2, height / 2)
            pg.static_box(pg.FIX_PREFIX + '_destination', center, (f1 - f0, l1 - l0, height), pg.yaw_of(dst[1]))
            configure_physics(st, self.robot['prim'], pg.ITEM_PATH)
        # The #40 tray and chassis planning volumes are authored at the spawn pose.
        self.initial_base = base
        self.initial_tray = world_pose(pg.TRAY_PATH)
        self.initial_env = list(pg.ENV_BOXES)
        self.initial_body = list(pg.PLAN_ONLY_BOXES)

    def bind(self, resources):
        pg = self.pg
        args = pg.gs.args
        self.motion = pg.gs.StandaloneArmMotion(self.world, self.robot, self.cfg, 'previous',
                                                'smooth', args.cart_speed, args.ang_speed, args.joint_speed)
        self.motion.attach_physics(self.world)
        resources.callback(self.world.remove_physics_callback, self.motion.physics_callback_name)

    def _refresh_geometry(self, base, tray):
        pg = self.pg

        def transform(box, before, after):
            name, center, size, angle = box
            rotation = q_mul(after[1], q_inv(before[1]))
            center = after[0] + q_rot(rotation, np.asarray(center) - before[0])
            return name, center, size, angle + pg.yaw_of(yaw_quat(rotation))

        pg.ENV_BOXES[:] = [
            transform(box, self.initial_tray, tray) if box[0].startswith(pg.TRAY_PATH + '/') else box
            for box in self.initial_env
        ]
        pg.PLAN_ONLY_BOXES[:] = [transform(box, self.initial_base, base) for box in self.initial_body]
        pg.own.tray_top = float((tray[0] + q_rot(tray[1], [0., 0., pg.own.base_tray_plate]))[2])

    def item_on_tray(self, tray=None):
        pg = self.pg
        if tray is None:
            tray = world_pose(pg.TRAY_PATH)
        item = world_pose(pg.ITEM_PATH)
        if tray is None or item is None:
            return False
        mesh = pg.item_mesh_points_local(pg.stage().GetPrimAtPath(pg.ITEM_PATH))
        if not len(mesh):
            return False
        local = (item[0] + mesh @ pg.rotm(item[1]).T - tray[0]) @ pg.rotm(tray[1])
        half = np.asarray(self.placement['base_tray']['inner_size_m']) / 2
        bottom_gap = float(local[:, 2].min()) - pg.own.base_tray_plate
        return bool(np.all(np.abs(local[:, :2]) <= half) and -0.002 <= bottom_gap <= 0.025)

    def start(self, cid, op, arg):
        pg = self.pg
        if op == 'pick':
            if arg != self.case['item']:
                return Rejected(cid, 'wrong_item_for_robot')
            if self.onboard:
                return Rejected(cid, 'already_loaded')
            dock = self.support
        else:
            if arg not in self.case['presets']:
                return Rejected(cid, 'unknown_preset')
            if not self.onboard:
                return Rejected(cid, 'not_loaded')
            dock = self.case['presets'][arg]
        base = world_pose(self.base_path)
        nominal = self._dock_pose(dock)
        if (base is None or np.linalg.norm(base[0][:2] - nominal[0][:2]) > 0.15
                or abs(pg.wrap(pg.yaw_of(yaw_quat(base[1])) - pg.yaw_of(nominal[1]))) > 0.20):
            return Rejected(cid, 'not_at_grasp_station')
        tray = world_pose(pg.TRAY_PATH)
        if tray is None:
            return Rejected(cid, 'tray_pose_missing')
        if op == 'place' and not self.item_on_tray(tray):
            return Rejected(cid, 'item_missing_from_own_tray')
        self._refresh_geometry(base, tray)
        pg.own.out = str(self.output / uuid4().hex)
        Path(pg.own.out).mkdir(parents=True)
        pg.own.pick_from, pg.own.place_at = ('support', 'tray') if op == 'pick' else ('tray', 'support')
        center = pg.base_to_world(nominal, *pg.NOMINAL, pg.own.support_height)
        info = dict(self.placement, tray_center_xy=tray[0][:2].tolist(),
                    tray_yaw_deg=math.degrees(pg.yaw_of(tray[1])), tray_top=pg.own.tray_top,
                    table_place_xy=center[:2], support_pose=nominal)
        from physics_collision import CollisionAudit

        q = q_mul(yaw_quat(base[1]), self.cfg['arm']['grasp_quat'])
        st = pg.stage()
        pads = pg.grasp_diag.PadGap(st, self.robot['prim'])
        monitor = pg.Monitor(st, self.robot['prim'])
        audit = CollisionAudit(st, self.robot['prim'], pg.ITEM_PATH, pg.own.pick_from,
                               tray_path=pg.TRAY_PATH, fixture_prefix=pg.FIX_PREFIX)
        run = pg.Run(self.world, self.motion, self.robot, self.cfg, self.base_path,
                     q, info, monitor, pads, audit=audit)
        self.motion.grip_hold = None
        self.motion._seg = None
        self.motion._ik_prev = None
        return PerceptionTask(cid, self, run, op, dock)


class Rejected:
    done = True
    ok = False

    def __init__(self, cid, reason):
        self.cid, self.reason = cid, reason

    def step(self):
        pass

    def close(self):
        pass


class PerceptionTask:
    def __init__(self, cid, backend, run, op, dock):
        self.cid, self.backend, self.run, self.op, self.dock = cid, backend, run, op, dock
        self.done, self.ok, self.reason = False, False, ''
        self.started = time.monotonic()
        self._trace('start')

    def _trace(self, event):
        print('[pr40_grasp] ' + json.dumps({
            'event': event, 'robot': self.backend.robot['name'], 'cmd': self.cid,
            'item': self.backend.case['item'], 'op': self.op,
            'pick_from': self.run.pick_from, 'place_at': self.run.place_target,
            'wall_monotonic_s': time.monotonic(), 'sim_s': float(self.backend.world.current_time),
            'result': self.reason,
        }), flush=True)

    def step(self):
        audit = self.run.audit
        if audit.unexpected_event_count or audit.callback_errors:
            self.run.end(False, 'collision_audit_failed')
        elif time.monotonic() - self.started > self.backend.case['timeout_s']:
            self.run.end(False, 'physics_timeout')
        else:
            self.run.tick()
        audit.step = self.run._cur_step()
        self.done, self.ok, self.reason = self.run.finished, self.run.passed, self.run.reason
        if self.ok and self.op == 'pick':
            # #40 has verified contact and stability on its configured tray.
            # Check the object's live footprint on this robot's tray before acknowledging.
            self.ok = self.backend.item_on_tray()
            if not self.ok:
                self.reason = 'item_missing_from_own_tray'
            self.backend.onboard = self.ok
        elif self.ok:
            self.backend.onboard = False
            self.backend.support = self.dock

    def close(self):
        self.reason = self.reason or 'stopped'
        self._trace('end')
        self.run.monitor._sub = self.run.monitor._sub2 = self.run.audit._subscription = None
        if self.run.cam is not None:
            self.run.cam.close()
