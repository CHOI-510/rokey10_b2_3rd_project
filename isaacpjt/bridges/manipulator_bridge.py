"""Per-robot Isaac execution and ownership of manipulation commands."""
import math
import time

from arm_link import ArmLink, HomeTimer, home_result, q_mul, q_rot, set_world_pose, toolbox_slot_seated, world_pose
try:
    from arm_motion import SmoothArmMotion as ArmMotion
except ImportError:
    from arm_motion import ArmMotion

from .skill_registry import create_task
from .observation import Observation
from shop_config import robot_model


class SkillExecutor:
    """로봇 1대의 팔 명령 처리 (명령 받기 → ArmTask 실행 → 팔 접기 → 결과 보내기).

    주행 중 팔이 몸체 밖으로 나가 있으면 Nav2 footprint 밖이라 부딪힌다.
    그래서 시작할 때와 pick / place 가 끝날 때마다 home(주행 자세)으로 접은 뒤 결과를 보낸다.
    잡은 공구는 동작이 없는 동안(주행 중)에도 매 프레임 그리퍼를 따라간다.
    """

    def __init__(self, context, *, local_only=False):
        world, rcfg, cfg = context.world, context.robot_config, context.scene_config
        self.link = ArmLink(rcfg['name'], local_only=True) if local_only else ArmLink(rcfg['name'])
        self.local_only = local_only
        self.motion = ArmMotion(world, rcfg, cfg)
        if hasattr(self.motion, 'attach_physics'):
            self.motion.attach_physics(world)
        self.world = world
        self.rcfg, self.cfg = rcfg, cfg
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
        self.held = {}
        self.toolbox_slots = {}
        self.toolbox_batch = None
        self.toolbox_load_uncertain = False
        self.task = None
        self.toolbox_camera = None
        self.surface_gripper = None
        self.observation = Observation()
        self.local_result = None
        self.local_cid = None
        self.suspended_task = None
        self.local_cancel = False
        self.pending = None
        self.coop_locked = False
        self._start_home()

    def _start_home(self):
        if hasattr(self.motion, 'reset_interpolation'):
            self.motion.reset_interpolation()
        self.stow_ack = False
        self.homing = True
        self.home_timer = None                # Play 후 첫 프레임부터 셈

    def readiness(self):
        snapshot = {
            'robot': self.rcfg['name'], 'model': 'ur10e_mobile',
            'hardware': self.rcfg.get('hardware'), 'sim_time': self.world.current_time,
            'joints_rad': [], 'finger_rad': None, 'stowed': False,
            'busy': bool(self.homing or self.task or self.pending or self.coop_locked or self.observation.active),
            'recovery_idle': not (self.suspended_task or self.toolbox_batch is not None),
            'item_id': self.held.get('item_id', ''),
            'load': ('tray' if self.held.get('in_base_tray') else 'gripper') if self.held.get('item') else 'empty',
        }
        if self.toolbox_slots:
            snapshot['load'] = 'tray'
            snapshot['toolbox_slots'] = sorted(self.toolbox_slots)
        if self.toolbox_load_uncertain or self.toolbox_batch is not None:
            snapshot['load'] = 'unconfirmed'
        if self.motion.robot is not None:
            try:
                q = [float(v) for v in self.motion._positions(self.motion.arm)]
                finger = self.motion._positions(self.motion.finger) if snapshot['hardware'] != 'suction' else None
                snapshot['joints_rad'] = q
                snapshot['finger_rad'] = float(finger[0]) if finger is not None else None
                home = robot_model()['home_deg']
                snapshot['stowed'] = (self.stow_ack and len(q) == len(home)
                                      and all(abs(math.degrees(a) - b) <= 4.2 for a, b in zip(q, home)))
            except (AttributeError, IndexError, TypeError, ValueError, RuntimeError):
                snapshot['stowed'] = False
        if self.toolbox_load_uncertain:
            snapshot['stowed'] = False
        if snapshot['hardware'] == 'suction':
            from suction.grip_state import is_released, read_attachment

            try:
                released = self.surface_gripper is not None and is_released(*read_attachment(self.surface_gripper))
            except (RuntimeError, IndexError, TypeError, AttributeError):
                released = False
            if not released:
                snapshot['load'] = 'unconfirmed'
                snapshot['stowed'] = False
        return snapshot

    def _follow(self):
        if not (self.attach and self.held.get('item') and 'offset' in self.held):
            return
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None:
            return
        dp, dq = self.held['offset']
        set_world_pose(self.held['item'], tcp[0] + q_rot(tcp[1], dp), q_mul(tcp[1], dq))

    def _busy(self):
        nxt = self.link.take()
        if nxt:
            self.link.reply(nxt[0], False, 'busy')

    def start(self, request):
        """Submit a standalone stage to this same executor when idle."""
        cid, op, argument, pose = request
        if self.homing or self.pending is not None or self.task is not None or self.coop_locked:
            raise RuntimeError('arm is busy')
        if self.toolbox_load_uncertain or self.toolbox_slots:
            raise RuntimeError('toolbox load reconciliation required')
        if op == 'recovery' and self.held.get('item'):
            raise RuntimeError('recovery requires load reconciliation before stow')
        self.local_cid = cid
        self.local_result = None
        self.local_cancel = False
        if self.suspended_task is not None:
            suspended = self.suspended_task
            permitted = {'precision_observe': ('precision_recognize', 'near_align', 'grasp'),
                         'precision_recognize': ('near_align', 'grasp'), 'near_align': ('grasp',)}
            if op not in permitted[suspended.stage_name] or argument != suspended.arg:
                raise RuntimeError('cannot interrupt a suspended toolbox stage')
            self.task = suspended.resume(cid, op)
            self.suspended_task = None
        elif op in ('home', 'stow', 'recovery'):
            self.pending = (cid, True, '')
            self._start_home()
        else:
            self.task = create_task(self, cid, op, argument, pose)

    def close(self):
        for task in (self.task, self.suspended_task, self.held.get('suspended_toolbox')):
            if task is not None and hasattr(task, 'close'):
                task.close()
        self.link.close()

    def cancel(self):
        self.local_cancel = True

    def result(self):
        return self.local_result

    def _reply(self, cid, ok, reason):
        if cid == self.local_cid:
            self.local_result = (ok, reason)
            self.local_cid = None
        else:
            self.link.reply(cid, ok, reason)

    def _start_toolbox_batch(self, cid, op, item, pose):
        slots = self.rcfg.get('base_tray_slots', {})
        if (self.cfg.get('tray_profile') != 'pocket' or self.rcfg.get('hardware') != 'gripper'
                or item not in ('toolbox_A', 'toolbox_B') or not slots.get(item)
                or self.attach or self.held.get('item') or not self.readiness()['stowed']):
            raise ValueError('toolbox_batch_unavailable')
        if not all(toolbox_slot_seated(self.rcfg, load) for load in self.toolbox_slots.values()):
            self.toolbox_load_uncertain = True
            raise ValueError('toolbox_batch_drift_unverifiable')
        if op == 'toolbox_batch_pick':
            if item in self.toolbox_slots:
                raise ValueError('toolbox_slot_occupied')
            if pose is None:
                raise ValueError('toolbox_batch_requires_fresh_scan')
            payload = {}
            self.task = create_task(self, cid, 'pick', item, pose, held=payload,
                                    occupied_slot=next(iter(self.toolbox_slots), None))
        else:
            if item not in self.toolbox_slots:
                raise ValueError('toolbox_slot_empty')
            payload = self.toolbox_slots[item]
            self.task = create_task(self, cid, 'place', 'rack', None, held=payload)
        self.toolbox_batch = (op, item, payload)

    def _finish_toolbox_batch(self):
        op, item, payload = self.toolbox_batch
        self.toolbox_batch = None
        cid, ok, reason = self.pending
        if ok and op == 'toolbox_batch_pick' and toolbox_slot_seated(self.rcfg, payload):
            self.toolbox_slots[item] = payload
        elif ok and op == 'toolbox_batch_return' and not payload:
            self.toolbox_slots.pop(item)
        else:
            self.toolbox_load_uncertain = True
        if not all(toolbox_slot_seated(self.rcfg, load) for load in self.toolbox_slots.values()):
            self.toolbox_load_uncertain = True
        if self.toolbox_load_uncertain:
            self.pending = (cid, False, f'{reason or "toolbox_batch_load"}_unverifiable')

    def _stop_toolbox_batch(self, reason):
        cid = self.task.cid
        if hasattr(self.task, 'close'):
            self.task.close()
        if hasattr(self.motion, 'reset_interpolation'):
            self.motion.reset_interpolation()
        try:
            if self.motion._ready():
                self.motion.robot.set_dof_position_targets(
                    self.motion._positions(self.motion.arm), dof_indices=self.motion.arm)
        except (RuntimeError, ValueError, AttributeError) as exc:
            print(f'[toolbox] arm hold unconfirmed: {exc}', flush=True)
        self.task = self.toolbox_batch = None
        self.local_cancel = False
        self.toolbox_load_uncertain = True
        self.stow_ack = False
        self._reply(cid, False, f'{reason}_unverifiable')

    def _hold_unconfirmed_task(self, reason):
        cid = self.task.cid
        try:
            self.task.close()
            self.motion.reset_interpolation()
            if self.motion._ready():
                self.motion.robot.set_dof_position_targets(
                    self.motion._positions(self.motion.arm), dof_indices=self.motion.arm)
        except (RuntimeError, ValueError, AttributeError) as exc:
            print(f'[worker_tray] hold unconfirmed: {exc}', flush=True)
        self.task = None
        self.local_cancel = False
        self.stow_ack = False
        self.toolbox_load_uncertain = True
        self._reply(cid, False, reason)

    def step(self):
        self.link.spin()
        if hasattr(self.motion, 'coop_paused'):
            self.motion.coop_paused = bool(self.coop_locked)
        if self.coop_locked:
            self._busy()
            return
        if self.homing:
            if self.home_timer is None:
                self.home_timer = HomeTimer(self.world.current_time, time.monotonic())
            r = self.motion.home()
            self._follow()
            now = time.monotonic()
            left = self.home_timer.remaining(self.world.current_time, now)
            if now >= getattr(self, '_home_diag_t', 0.0):           # 진단: 접기 진행 상황 5 s 마다
                self._home_diag_t = now + 5.0
                print(f'[run_sim] {self.rcfg["name"]} 팔 접기 {r} · 남은 {left:.1f}s '
                      f'· pending={self.pending}', flush=True)
            if r == 'running' and left > 0:
                self._busy()
                return
            if r != 'done':
                print(f'[run_sim] {self.rcfg["name"]} 팔 접기 {r} (timeout 또는 fail)', flush=True)
            # 접힌 것까지 확인돼야 ok · stopped. 못 접었으면 주행하면 안 되므로 home_failed · stop_home_failed
            if r == 'done' and self.rcfg['name'] == 'robot3':
                print('[run_sim] robot3 팔 접기 완료 (home=done)', flush=True)
            self.stow_ack = r == 'done'
            self.pending = home_result(self.pending, r)
            if self.toolbox_batch is not None:
                self._finish_toolbox_batch()
            elif (self.pending and not self.pending[1] and self.held.get('item')
                    and not self.held.get('in_base_tray')):
                cid, _, reason = self.pending
                self.pending = (cid, False, f'{reason or "arm_stop"}_load_unverifiable')
            self.homing = False
            if self.toolbox_camera is not None:
                self.toolbox_camera.scan_home_result(r)
            if self.pending:
                self._reply(*self.pending)
                self.pending = None
            return
        if self.task is None:
            if (not self.toolbox_load_uncertain and self.toolbox_camera is not None
                    and self.observation.step(self, self.toolbox_camera, self.world.current_time, time.monotonic())):
                self._busy()
                return
            self._follow()
            cmd = self.link.take()
            if cmd:
                cid, op, arg = cmd[0], cmd[1], cmd[2]
                cv_pose = cmd[3] if len(cmd) >= 4 else None
                if self.link.stop_requested(cid):       # 기다리는 동안 중단됨 → 움직이지 않고 응답
                    self.link.reply(cid, False, 'stopped')
                    return
                try:
                    if self.toolbox_load_uncertain:
                        raise ValueError('toolbox_batch_load_unverifiable')
                    if op == 'pick' and (self.attach or self.cfg['items'].get(arg, {}).get('teleport')):
                        raise ValueError('test_only_pick_unavailable')
                    if op in ('toolbox_batch_pick', 'toolbox_batch_return'):
                        self._start_toolbox_batch(cid, op, arg, cv_pose)
                    elif self.toolbox_slots:
                        raise ValueError('toolbox_batch_slots_not_empty')
                    else:
                        self.task = create_task(self, cid, op, arg, cv_pose)
                except ValueError as exc:
                    self.link.reply(cid, False, str(exc))
            return
        if self.local_cancel or self.link.stop_requested(self.task.cid):     # 관제 취소 · 비상정지 → 지금 동작 버리고 접은 뒤 응답
            if getattr(self.task, 'requires_manual_recovery', False):
                prefix = getattr(self.task, 'recovery_prefix', 'worker_tray_mobile')
                self._hold_unconfirmed_task(f'{prefix}_stopped_unverifiable')
                return
            if self.toolbox_batch is not None:
                self._stop_toolbox_batch('toolbox_batch_stopped')
                return
            reason = 'stopped'
            if hasattr(self.task, 'close'):
                driving = getattr(self.task, 'approaching', False)
                self.task.close()
                if not driving:
                    reason = 'toolbox_stop_unverifiable'
            self.local_cancel = False
            self.pending = (self.task.cid, False, reason)
            self.task = None
            self._start_home()
            return
        try:
            self.task.step(self.world.current_time)
        except Exception as exc:
            if getattr(self.task, 'requires_manual_recovery', False):
                prefix = getattr(self.task, 'recovery_prefix', 'worker_tray_mobile')
                print(f'[{prefix}] execution fault: {exc}', flush=True)
                self._hold_unconfirmed_task(f'{prefix}_fault_unverifiable')
                return
            if self.toolbox_batch is None:
                raise
            print(f'[toolbox] batch skill fault: {exc}', flush=True)
            self._stop_toolbox_batch('toolbox_batch_error')
            return
        if self.task.done:
            if not self.task.ok and getattr(self.task, 'requires_manual_recovery', False):
                prefix = getattr(self.task, 'recovery_prefix', 'worker_tray_mobile')
                reason = self.task.reason or f'{prefix}_recovery'
                self._hold_unconfirmed_task(reason if reason.endswith('_unverifiable') else f'{reason}_unverifiable')
                return
            if self.toolbox_batch is not None and not self.task.ok:
                self._stop_toolbox_batch(self.task.reason or 'toolbox_batch_failed')
                return
            print(f'[run_sim] {self.rcfg["name"]} {self.task.cid} 동작 종료 ok={self.task.ok} '
                  f'reason={self.task.reason!r} → 접기 시작', flush=True)
            self.pending = (self.task.cid, self.task.ok, self.task.reason)
            if getattr(self.task, 'suspended', False) and self.task.stage_name != 'grasp':
                self.suspended_task = self.task
            local = self.task.cid == self.local_cid
            self.task = None
            if local and (self.suspended_task or (self.held.get('item') and not self.held.get('in_base_tray'))):
                # A staged grasp stays at its physically verified lift pose.
                self._reply(*self.pending)
                self.pending = None
            else:
                self._start_home()
        else:
            self._busy()
