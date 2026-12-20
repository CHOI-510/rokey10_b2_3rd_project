"""팔 서버 (PC A) · 0.5차 = Isaac 연동(bridge) 방식. 로봇 namespace 안에서 뜬다 → /robotN/pick_place

0.5차에서는 IK 를 이 노드가 계산하지 않는다. Isaac 스크립트가 팔 동작을 직접 실행하고,
이 노드는 PickPlace 액션 ↔ 표준 문자열 토픽만 번역한다. (Isaac 은 repair_interfaces 를 import 못 함)

  관제 ──PickPlace──▶ pick_place_server ──/robotN/arm_cmd (String)──▶ Isaac
                                       ◀──/robotN/arm_result (String)──

약속 (docs/INTERFACES.md 「Isaac 표준 브리지 계약」)
  arm_cmd    : "<id> pick <item>"   |  "<id> place <preset>"  |  "<id> stop" (액션 취소 시 · Isaac 이 그 동작을 버리고 접음)
  arm_result : "<id> ok"            |  "<id> fail <이유>"
  id 는 "<세션>-<번호>" (노드를 켤 때마다 세션이 바뀜 → 재시작해도 Isaac 이 이전 id 로 착각해 무시하지 않음).
  다른 id 의 결과는 무시한다.

TODO(지환 · 1차 이후): MoveIt 으로 바꿀 때는 _send() 자리만 바뀐다 (docs/ROADMAP.md 「MoveIt」).
"""
import itertools
import math
import os
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import PickPlace
from std_msgs.msg import String
from std_srvs.srv import SetBool

from repair_common import names
from repair_common.config_loader import load_timing

from .observed_pick import observed_pick_command


SUCTION_ITEMS = ('stock_box_l', 'stock_box_s')


class PickPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_place_server')
        timing = load_timing()
        pp = timing['pick_place']
        self.declare_parameter('toolbox_slot_execution', False)
        self.declare_parameter('timeout', float(pp['server_s']))
        self.declare_parameter('stop_timeout', float(pp['stop_s']))
        self.declare_parameter('observed_pick', False)
        self.declare_parameter('toolbox_seed_max_age_s', 0.0)
        self.declare_parameter('retail_observation_max_age_s', 0.0)   # 판매품: 관측 뒤 팔 접기까지 포함 (0 = 일반 제한)
        self.declare_parameter('stock_observation_max_age_s', float(timing['sensor_freshness_s'].get('stock_observation_age_s', 20.0)))
        self.declare_parameter('max_pick_observation_age_s', float(timing['sensor_freshness_s']['pick_observation_age_s']))
        cb = ReentrantCallbackGroup()
        self._ids = itertools.count(1)
        self._session = f'{(int(time.time()) ^ os.getpid()) & 0xffff:04x}'
        self._lock = threading.Lock()
        self._waiting = {}                              # id → [Event, 결과 문자열]
        self._busy = False

        self._toolbox_drive = self.create_client(SetBool, 'move_to_server/toolbox_drive', callback_group=cb)
        self._stock_retreat = self.create_client(SetBool, 'move_to_server/stock_retreat', callback_group=cb)
        self._pub = self.create_publisher(String, names.ARM_CMD, 10)
        self.create_subscription(String, names.ARM_RESULT, self._on_result, 10, callback_group=cb)
        self._server = ActionServer(
            self, PickPlace, names.PICK_PLACE, execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.get_logger().info(f'bridge 대기 · {self.resolve_topic_name(names.ARM_CMD)} ↔ '
                               f'{self.resolve_topic_name(names.ARM_RESULT)}')

    # ── 액션
    def _on_goal(self, _goal):
        with self._lock:
            if self._busy:                              # 팔은 한 번에 하나
                self.get_logger().warn('이미 동작 중 → goal 거절')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        g = gh.request
        res = PickPlace.Result()
        try:
            slot_kind, _, slot_id = g.preset.partition(':')
            slot_pick = slot_kind in ('toolbox_slot', 'toolbox_slot_approach') and g.mode == PickPlace.Goal.PICK
            slot_return = slot_kind == 'rack_slot' and g.mode == PickPlace.Goal.PLACE
            if slot_kind in ('toolbox_slot', 'toolbox_slot_approach', 'rack_slot') and (
                    not (slot_pick or slot_return) or g.item not in ('toolbox_A', 'toolbox_B')
                    or not slot_id.isidentifier() or not self.get_parameter('toolbox_slot_execution').value):
                res.message = 'toolbox_slot_executor_unavailable'
                gh.abort()
                return res
            retail_pick = g.mode == PickPlace.Goal.PICK and g.preset == 'retail_pick'
            if retail_pick and g.item not in ('engine_oil', 'washer_fluid', 'bulb_box'):
                res.message = 'retail_pick_invalid_item'
                gh.abort()
                return res
            if g.mode == PickPlace.Goal.PICK:
                body = f'pick {g.item}'
                seed_max_age = self.get_parameter('toolbox_seed_max_age_s').value if g.item in ('toolbox_A', 'toolbox_B') else 0.0
                if retail_pick:
                    seed_max_age = self.get_parameter('retail_observation_max_age_s').value
                elif g.item in SUCTION_ITEMS:
                    seed_max_age = self.get_parameter('stock_observation_max_age_s').value
                if retail_pick or slot_pick or self.get_parameter('observed_pick').value or seed_max_age > 0 or g.item in SUCTION_ITEMS:
                    try:
                        body = observed_pick_command(
                            g.item, g.pose, self.get_namespace().strip('/'),
                            self.get_clock().now().nanoseconds,
                            seed_max_age or self.get_parameter('max_pick_observation_age_s').value,
                        )
                    except ValueError as exc:
                        res.message = str(exc)
                        if gh.is_cancel_requested:
                            gh.canceled()
                        else:
                            gh.abort()
                        return res
                else:
                    # #43: Detect 가 돌려준 유효 base_link 3D 좌표(z>0.35m, fake 더미 z=0.10 제외)면 Isaac 파지점으로 전달
                    p = g.pose.pose.position
                    q = g.pose.pose.orientation
                    if (g.pose.header.frame_id
                            and all(math.isfinite(v) for v in (p.x, p.y, p.z, q.z, q.w))
                            and p.z > 0.35 and math.hypot(p.x, p.y) > 0.10):
                        yaw = 2.0 * math.atan2(q.z, q.w) if (q.z * q.z + q.w * q.w) > 1e-6 else 0.0
                        body = f'pick {g.item} {p.x:.4f} {p.y:.4f} {p.z:.4f} {yaw:.4f}'
                if retail_pick:
                    ok, res.message = self._send_with_drive_held(gh, body.replace('pick_cv ', 'retail_pick_cv ', 1))
                elif slot_pick:
                    command = 'toolbox_approach_cv' if slot_kind == 'toolbox_slot_approach' else 'pick_cv'
                    body = body.replace(f'pick_cv {g.item} ', f'{command} {g.item}:{slot_id} ', 1)
                    ok, res.message = self._send_with_drive_held(gh, body)
                elif g.preset == 'toolbox_approach':
                    if not body.startswith('pick_cv ') or seed_max_age <= 0.0:
                        res.message = 'toolbox_approach_requires_fresh_scan'
                        gh.abort()
                        return res
                    ok, res.message = self._send_with_drive_held(
                        gh, body.replace('pick_cv ', 'toolbox_approach_cv ', 1))
                elif g.preset == 'toolbox_batch_pick':
                    if not body.startswith('pick_cv ') or seed_max_age <= 0.0:
                        res.message = 'toolbox_batch_requires_fresh_scan'
                        gh.abort()
                        return res
                    ok, res.message = self._send_with_drive_held(
                        gh, body.replace('pick_cv ', 'toolbox_batch_pick_cv ', 1))
                elif g.item in SUCTION_ITEMS:
                    ok, res.message = self._send_with_drive_held(gh, body, stock_retreat=True)
                else:
                    ok, res.message = self._send(gh, body)
            elif g.mode == PickPlace.Goal.PLACE:
                preset = g.preset or 'tray'
                send = self._send_with_drive_held if g.item in SUCTION_ITEMS else self._send
                if (preset in ('tray', 'rack') and g.item in ('toolbox_A', 'toolbox_B')
                        and self.get_parameter('toolbox_seed_max_age_s').value > 0):
                    send = self._send_with_drive_held
                if preset.startswith('retail_place:'):
                    workplace = preset.partition(':')[2]
                    if g.item not in ('engine_oil', 'washer_fluid', 'bulb_box') or not workplace.isidentifier():
                        ok, res.message = False, 'retail_place_invalid_request'
                    else:
                        ok, res.message = self._send_with_drive_held(gh, f'place {preset}')
                elif slot_return:
                    ok, res.message = self._send_with_drive_held(gh, f'place {preset}')
                elif preset.startswith('worker_tray_mobile:'):
                    if (g.item not in ('toolbox_A', 'toolbox_B') or not preset.partition(':')[2].isidentifier()
                            or self.get_parameter('toolbox_seed_max_age_s').value <= 0):
                        ok, res.message = False, 'worker_tray_mobile_invalid_request'
                    else:
                        ok, res.message = self._send_with_drive_held(gh, f'place {preset}')
                elif preset == 'toolbox_batch_return':
                    if g.item in ('toolbox_A', 'toolbox_B') and self.get_parameter('toolbox_seed_max_age_s').value > 0:
                        ok, res.message = self._send_with_drive_held(gh, f'toolbox_batch_return {g.item}')
                    else:
                        ok, res.message = False, 'toolbox_batch_requires_pocket'
                else:
                    place_arg = f'tray:{g.item}' if g.item in SUCTION_ITEMS and preset == 'tray' else preset
                    ok, res.message = send(gh, f'place {place_arg}')
            else:
                ok, res.message = False, 'invalid_mode'
        finally:
            with self._lock:
                self._busy = False
        if gh.is_cancel_requested:
            if ok:
                res.message = 'cancel_outcome_unconfirmed'
            gh.canceled()
            return res
        if ok:
            gh.succeed()
            res.success = True
        else:
            gh.abort()
        return res

    def _send_with_drive_held(self, gh, body, *, stock_retreat=False):
        if not self._set_toolbox_drive(True):
            return False, 'toolbox_drive_unconfirmed'
        if stock_retreat and not self._set_drive_service(self._stock_retreat, True):
            if not self._set_toolbox_drive(False):
                return False, 'suction_retreat_drive_unconfirmed'
            return False, 'suction_retreat_channel_unavailable'
        try:
            ok, message = self._send(gh, body)
        finally:
            if stock_retreat and not self._set_drive_service(self._stock_retreat, False):
                ok, message = False, 'suction_retreat_stop_unconfirmed'
        if message in ('timeout', 'stop_unconfirmed') or message.endswith(('home_failed', '_unverifiable', '_unconfirmed')):
            return ok, message
        if not self._set_toolbox_drive(False):
            return False, 'toolbox_drive_unconfirmed'
        return ok, message

    def _set_toolbox_drive(self, enabled):
        return self._set_drive_service(self._toolbox_drive, enabled)

    @staticmethod
    def _set_drive_service(client, enabled):
        if not client.service_is_ready():
            return False
        done = threading.Event()
        future = client.call_async(SetBool.Request(data=enabled))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(3.0):
            future.cancel()
            return False
        return future.exception() is None and bool(future.result().success)

    # ── Isaac 과 주고받기
    def _send(self, gh, body: str):
        """→ (ok, message). 취소면 message 로 접기까지 확인됐는지 구분."""
        if gh.is_cancel_requested:                       # 수락 직후 이미 취소 → Isaac 에 보내지 않음 (움직인 적 없음)
            return False, 'stopped'
        cid = f'{self._session}-{next(self._ids)}'
        ev = threading.Event()
        with self._lock:
            self._waiting[cid] = [ev, '']
        self._pub.publish(String(data=f'{cid} {body}'))
        self.get_logger().info(f'→ Isaac: {cid} {body}')

        timeout = self.get_parameter('timeout').value
        waited, stop_sent = 0.0, False
        while not ev.wait(0.1):
            waited += 0.1
            if gh.is_cancel_requested:
                self._pub.publish(String(data=f'{cid} stop'))     # Isaac 에도 중단 전달
                self.get_logger().warn(f'{cid} 취소 → Isaac 에 stop')
                stop_sent = True
                ev.wait(float(self.get_parameter('stop_timeout').value))   # 접고 응답할 때까지
                break
            if waited > timeout:
                self._pub.publish(String(data=f'{cid} stop'))
                self.get_logger().error(f'{cid} {body} 시간 초과 ({timeout:.0f}s) · Isaac 쪽 응답 없음')
                stop_sent = True
                ev.wait(float(self.get_parameter('stop_timeout').value))
                break
        with self._lock:
            _, result = self._waiting.pop(cid)
        word, _, reason = result.partition(' ')
        if word == 'ok':
            return True, ''
        if not result:
            msg = 'stop_unconfirmed' if stop_sent else 'timeout'
            self.get_logger().error(f'{cid} {msg} · 팔 상태 확인 필요')
            return False, msg
        self.get_logger().warn(f'← Isaac: {cid} {result}')
        return False, reason                             # stopped · stop_home_failed · home_failed · 그 밖의 실패 이유

    def _on_result(self, msg: String):
        parts = msg.data.strip().split(' ', 1)
        if len(parts) < 2:
            self.get_logger().warn(f'형식이 다른 결과 무시: "{msg.data}"')
            return
        cid, result = parts
        with self._lock:
            slot = self._waiting.get(cid)
            if slot is None:
                return                                  # 이미 끝난 id · 중복 응답
            slot[1] = result
            slot[0].set()
        self.get_logger().info(f'← Isaac: {cid} {result}')


def main():
    rclpy.init()
    node = PickPlaceServer()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
