"""Bridge the #40 frame-driven grasp runner to one running Isaac world."""
import importlib.util
import json
import math
import time
from pathlib import Path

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
        self.carry = None
        self.support = 'source'
        self.carry_fault = ''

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
            self.placement, _ = pg.place_scene(self.robot, src, q, carry_only=True)
            dst = self._dock_pose('destination')
            f0, f1, l0, l1 = pg.own.flat_rect
            height = pg.own.support_height
            center = pg.base_to_world(dst, (f0 + f1) / 2, (l0 + l1) / 2, height / 2)
            pg.static_box(pg.FIX_PREFIX + '_destination', center, (f1 - f0, l1 - l0, height), pg.yaw_of(dst[1]))
            configure_physics(st, self.robot['prim'], pg.ITEM_PATH)
        # Bounds in the moving chassis frame, for payload clearance during arm motion.
        bbox = pg.UsdGeom.BBoxCache(pg.Usd.TimeCode.Default(), ['default', 'render'])
        body = st.GetPrimAtPath(self.base_path)
        self.body_boxes = []
        for name, links in (('body', (self.base_path, self.robot['prim'] + '/top_link')),
                            ('pedestal', (self.robot['prim'] + '/mid_mount/arm_pedestal',))):
            bounds = [bbox.ComputeRelativeBound(st.GetPrimAtPath(link), body).ComputeAlignedRange()
                      for link in links]
            lo = np.min([np.array(bound.GetMin()) for bound in bounds], axis=0)
            hi = np.max([np.array(bound.GetMax()) for bound in bounds], axis=0)
            self.body_boxes.append((name, (lo + hi) / 2, (hi - lo) / 2))

    def bind(self, resources):
        pg = self.pg
        args = pg.gs.args
        self.motion = pg.gs.StandaloneArmMotion(self.world, self.robot, self.cfg, 'previous',
                                                'smooth', args.cart_speed, args.ang_speed, args.joint_speed)
        self.motion.attach_physics(self.world)
        resources.callback(self.world.remove_physics_callback, self.motion.physics_callback_name)

    def idle(self):
        if self.carry is None or self.carry_fault:
            return
        run = self.carry.run
        if run.audit.unexpected_event_count or run.audit.callback_errors:
            self.carry_fault = 'carry_collision'
        elif not self.carry.retained() or not self.carry.driving_pose():
            self.carry_fault = 'carry_lost'
        if self.carry_fault:
            self.carry.reason = self.carry_fault
            self.carry._trace('carry_fault')

    def start(self, cid, op, arg):
        pg = self.pg
        if self.carry_fault:
            return Rejected(cid, self.carry_fault)
        if op == 'pick':
            if arg != self.case['item'] or self.carry is not None:
                return Rejected(cid, 'already_holding' if self.carry else 'wrong_item_for_robot')
            dock = self.support
        else:
            if arg not in self.case['presets'] or self.carry is None:
                return Rejected(cid, 'unknown_preset' if arg not in self.case['presets'] else 'not_holding')
            dock = self.case['presets'][arg]
        base = world_pose(self.base_path)
        nominal = self._dock_pose(dock)
        if (base is None or np.linalg.norm(base[0][:2] - nominal[0][:2]) > 0.15
                or abs(pg.wrap(pg.yaw_of(yaw_quat(base[1])) - pg.yaw_of(nominal[1]))) > 0.20):
            return Rejected(cid, 'not_at_grasp_station')
        pg.PLAN_ONLY_BOXES[:] = [(name, base[0] + q_rot(base[1], center), half,
                                  pg.yaw_of(yaw_quat(base[1]))) for name, center, half in self.body_boxes]
        pg.own.out = str(self.output / cid)
        Path(pg.own.out).mkdir(parents=True, exist_ok=True)
        if op == 'place':
            run = self.carry.run
            run.base0 = base[0].copy()
            run._env_boxes = None
            run.audit.step = 'carry'
            run.monitor.item_contacts.clear()
            return PerceptionTask(cid, self, run, op, dock)

        from physics_collision import CollisionAudit

        q = q_mul(yaw_quat(base[1]), self.cfg['arm']['grasp_quat'])
        st = pg.stage()
        pads = pg.grasp_diag.PadGap(st, self.robot['prim'])
        monitor = pg.Monitor(st, self.robot['prim'])
        audit = CollisionAudit(st, self.robot['prim'], pg.ITEM_PATH,
                               tray_path=pg.TRAY_PATH, fixture_prefix=pg.FIX_PREFIX)
        run = pg.Run(self.world, self.motion, self.robot, self.cfg, self.base_path,
                     q, dict(self.placement), monitor, pads, audit=audit, carry_only=True)
        self.motion.grip_hold = None
        self.motion._seg = None
        self.motion._ik_prev = None
        return PerceptionTask(cid, self, run, op, dock)

    def close(self):
        if self.carry is not None:
            self.carry.dispose()
            self.carry = None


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
        self.pg = backend.pg
        if op == 'pick':
            run.steps += [('carry_home', self._carry_home)]
        else:
            run.finished = run.passed = False
            run.i, run.t_step = 0, 0.
            run.steps = [('place_plan', self._plan_place),
                         ('place_above', lambda: self._carry_move(self.above)),
                         ('lower', lambda: self._carry_move(self.release)),
                         ('release', run.s_release),
                         ('retreat_up', lambda: run.goto(self.above)),
                         ('swing_back', lambda: run.goto_joint(run.home_q, 'empty_home')),
                         ('verify', run.s_verify)]
            run.place_target = 'support'
            run.audit.pick_from = 'gripper'
            self.rel_mesh = backend.carry.rel_mesh
        self._trace('start')

    def _trace(self, event):
        print('[pr40_grasp] ' + json.dumps({
            'event': event, 'robot': self.backend.robot['name'], 'cmd': self.cid,
            'item': self.backend.case['item'], 'op': self.op,
            'wall_monotonic_s': time.monotonic(), 'sim_s': float(self.backend.world.current_time),
            'result': self.reason,
        }), flush=True)

    def retained(self):
        obj, tcp = self.run.item_pose(), self.run.tcp()
        if obj is None or tcp is None:
            return False
        offset = q_rot(q_inv(tcp[1]), obj[0] - tcp[0])
        rotation = q_mul(q_inv(tcp[1]), obj[1])
        return (np.linalg.norm(offset - self.run.rel0) <= 0.02
                and abs(float(np.dot(rotation, self.run.relq0))) >= math.cos(math.radians(10) / 2))

    def driving_pose(self):
        return np.max(np.abs(self.run.q_actual() - self.run.home_q)) < math.radians(2)

    def _carry_home(self):
        run, pg = self.run, self.pg
        if not self.retained():
            run.end(False, 'carry_lost')
            return 'fail'
        if not hasattr(self, 'rel_mesh'):
            tcp, obj = run.tcp(), run.item_pose()
            points = pg.item_mesh_points_local(pg.stage().GetPrimAtPath(pg.ITEM_PATH))
            if not len(points):
                return 'fail'
            self.rel_mesh = (obj[0] + points @ pg.rotm(obj[1]).T - tcp[0]) @ pg.rotm(tcp[1])
            run.m.ik.set_robot_base_pose(*world_pose(run.m.base))
            p, r = run.m.ik.compute_forward_kinematics('tool0', run.q_actual())
            world_points = tcp[0] + self.rel_mesh @ pg.rotm(tcp[1]).T
            self.tool_points = (world_points - p) @ r
            # Bound the cost of the sampled clearance checks. The full mesh is used at the drive gate.
            indices = np.linspace(0, len(self.tool_points) - 1, min(1500, len(self.tool_points)), dtype=int)
            plan = run.joint_chain(run.q_actual(), run.home_q, 'loaded_home', carry=self.tool_points[indices])
            if not plan['ok']:
                run.end(False, 'loaded_home_' + plan['why'])
                return 'fail'
        run.m.gripper(True)
        if run.goto_joint(run.home_q, 'loaded_home') != 'done':
            return 'running'
        tcp = run.tcp()
        base = world_pose(run.base_path)
        local = (tcp[0] + self.rel_mesh @ pg.rotm(tcp[1]).T - base[0]) @ pg.rotm(base[1])
        if not self.driving_pose() or np.any(np.abs(local[:, :2]) > self.backend.case['drive_half_extent_m']):
            run.end(False, 'loaded_drive_envelope')
            return 'fail'
        now = float(self.backend.world.current_time)
        if not hasattr(self, 'home_since'):
            self.home_since = now
        if now - self.home_since < 0.5:
            return 'running'
        run.end(True, 'holding_for_drive')
        return 'done'

    def _plan_place(self):
        run, pg = self.run, self.pg
        if not self.retained():
            run.end(False, 'carry_lost')
            return 'fail'
        nominal = self.backend._dock_pose(self.dock)
        source = self.backend._dock_pose(self.backend.support)
        quat = q_mul(q_mul(nominal[1], q_inv(source[1])), run.quat)
        center = pg.base_to_world(nominal, *pg.NOMINAL, pg.own.support_height)
        offset = self.rel_mesh @ pg.rotm(quat).T
        self.release = center - (offset.min(axis=0) + offset.max(axis=0)) / 2
        self.release[2] = center[2] + max(-offset[:, 2].min() + pg.own.release_drop,
                                          getattr(run, 'pad_low_closed', run.gm.pad_app[1]) + pg.own.pad_clear)
        self.above = self.release + [0., 0., max(pg.own.approach, 0.16)]
        tcp = run.tcp()
        seed = run.q_actual()
        carry = self.backend.carry.tool_points
        indices = np.linspace(0, len(carry) - 1, min(1500, len(carry)), dtype=int)
        ingress = run.strict_chain([tcp, (self.above, quat), (self.release, quat)], seed,
                                   'held_place', env='all', carry=carry[indices])
        if not ingress['ok']:
            run.end(False, 'held_place_' + ingress['why'])
            return 'fail'
        retreat = run.strict_chain([(self.release, quat), (self.above, quat)], ingress['_q_end'],
                                    'empty_retreat', env='all')
        if not retreat['ok']:
            run.end(False, 'empty_retreat_' + retreat['why'])
            return 'fail'
        home = run.joint_chain(retreat['_q_end'], run.home_q, 'empty_home')
        if not home['ok']:
            run.end(False, 'empty_home_' + home['why'])
            return 'fail'
        run.quat = quat
        run.pi['table_place_xy'] = center[:2]
        run.pi['support_pose'] = nominal
        run.m._seg = run.m._ik_prev = None
        return 'done'

    def _carry_move(self, position):
        if not self.retained():
            self.run.end(False, 'carry_lost')
            return 'fail'
        self.run.m.gripper(True)
        return self.run.goto(position)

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
            audit.step = 'carry'
            self.backend.carry = self
        elif self.ok:
            self.backend.support = self.dock
            self.backend.carry = None

    def close(self):
        self.reason = self.reason or 'stopped'
        self._trace('end')
        if self.ok and self.op == 'pick':
            if self.run.cam is not None:
                self.run.cam.close()
                self.run.cam = None
            return
        if self.op == 'place':
            self.backend.carry = None
        if not self.ok and (self.op == 'place' or self.run.m.grip_hold is not None):
            self.backend.carry_fault = self.reason
        self.dispose()

    def dispose(self):
        self.run.monitor._sub = self.run.monitor._sub2 = self.run.audit._subscription = None
        if self.run.cam is not None:
            self.run.cam.close()
            self.run.cam = None
