"""장비 서버 (PC A) · Isaac 연동(bridge) 방식. 장비 namespace 안에서 뜬다 → /lift_1/equipment_task 등

팔 서버(pick_place_server)와 같은 구조. Isaac 은 repair_interfaces 를 import 못 하므로
이 노드가 EquipmentTask 액션 ↔ 표준 문자열 토픽만 번역하고, 실제 동작은 Isaac 스크립트가 한다.

  관제 ──EquipmentTask──▶ equipment_bridge_server ──/<장비>/equip_cmd (String)──▶ Isaac
                                                 ◀──/<장비>/equip_result (String)──

약속 (docs/EQUIPMENT.md)
  equip_cmd    : "<id> <operation> [target]"         예) "a1b2-3 raise" · "a1b2-4 pick tire_rack"
  equip_result : "<id> ok [메모]" | "<id> fail <이유>" | "<id> phase <진행 상황>" (phase 는 여러 번 가능 · 선택)
  id = "<세션>-<번호>". 세션은 이 노드를 켤 때마다 바뀐다 → 노드를 재시작해도 Isaac 이 이전 id 로 착각하지 않음.
  Isaac 은 실제 상태(리프트 높이 · 차량 위치 · 화물)를 확인한 뒤에만 ok 를 보낸다.
  취소(stop)되면 "<id> stop" 을 보낸다 → Isaac 은 그 자리에서 멈추고 "<id> fail stopped".
  STOPPED 로 기록되는 건 Isaac 이 "fail stopped" 로 정지를 확인한 경우뿐 (응답이 없으면 '상태 확인 필요' 실패).
  수락 직후 이미 취소된 goal 은 Isaac 에 보내지 않는다.
"""
import itertools
import os
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import EquipmentTask
from std_msgs.msg import String

from repair_common import names
from repair_common.config_loader import load_equipment, load_timing


class EquipmentBridge(Node):
    def __init__(self):
        super().__init__('equipment_bridge_server')
        self.eid = self.get_namespace().strip('/')
        equipment = load_equipment()
        timing = load_timing()
        cfg = (equipment.get('equipment') or {}).get(self.eid)
        if cfg is None:
            raise ValueError(f'equipment.yaml 에 없는 장비 namespace: {self.eid}')
        self.ops = {op: list(t or []) for op, t in (cfg.get('ops') or {}).items()}
        # Allow the physical deadline to expire and its final result to reach ROS.
        vehicle_timing = timing.get('vehicle') or {}
        vehicle_budget_s = max(
            float(equipment['vehicle_execution_timeout_s']),
            float(vehicle_timing.get('control_s', 0.0)),
            float(vehicle_timing.get('link_s', 0.0)),
        )
        minimum_timeout = vehicle_budget_s + 5.0 if cfg['kind'] == 'vehicle' else 0.0
        self.declare_parameter('timeout', minimum_timeout or 120.0)
        self.minimum_timeout = minimum_timeout
        cb = ReentrantCallbackGroup()
        self._session = f'{(int(time.time()) ^ os.getpid()) & 0xffff:04x}'
        self._ids = itertools.count(1)
        self._lock = threading.Lock()
        self._waiting = {}                       # id → [Event, 결과, goal handle]
        self._busy = False
        self._pub = self.create_publisher(String, names.EQUIP_CMD, 10)
        self.create_subscription(String, names.EQUIP_RESULT, self._on_result, 10, callback_group=cb)
        self._server = ActionServer(
            self, EquipmentTask, names.EQUIPMENT_TASK, execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.get_logger().info(f'{self.eid} bridge 대기 · {self.resolve_topic_name(names.EQUIP_CMD)} ↔ '
                               f'{self.resolve_topic_name(names.EQUIP_RESULT)}')

    def _on_goal(self, g):
        targets = self.ops.get(g.operation)
        if targets is None or (targets and g.target not in targets):
            self.get_logger().warn(f'모르는 명령 거절: {g.operation} {g.target}')
            return GoalResponse.REJECT
        with self._lock:
            if self._busy:
                self.get_logger().warn('이미 동작 중 → goal 거절')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        g = gh.request
        res = EquipmentTask.Result()
        try:
            ok, msg = self._send(gh, f'{g.operation} {g.target}'.strip())
        finally:
            with self._lock:
                self._busy = False
        res.success, res.message = ok, msg
        if gh.is_cancel_requested:
            gh.canceled()
        elif ok:
            gh.succeed()
        else:
            gh.abort()
        return res

    def _send(self, gh, body: str):
        if gh.is_cancel_requested:               # 수락 직후 이미 취소됨 → Isaac 에 보내지도 않음 (움직인 적 없음)
            return False, 'stopped'
        cid = f'{self._session}-{next(self._ids)}'
        ev = threading.Event()
        with self._lock:
            self._waiting[cid] = [ev, '', gh]
        self._pub.publish(String(data=f'{cid} {body}'))
        self.get_logger().info(f'→ Isaac: {cid} {body}')
        timeout = max(self.minimum_timeout, float(self.get_parameter('timeout').value))
        end, stop_sent = time.monotonic() + timeout, False
        while not ev.wait(0.1):
            if gh.is_cancel_requested and not stop_sent:
                self._pub.publish(String(data=f'{cid} stop'))
                self.get_logger().warn(f'{cid} 정지 요청 → Isaac')
                stop_sent, end = True, time.monotonic() + 5.0      # 멈췄다는 응답은 5 초만 기다림
            if time.monotonic() > end:
                break
        with self._lock:
            _, result, _ = self._waiting.pop(cid)
        if not result:   # 정지 확인을 못 받았으면 stopped 가 아님 → 상태 확인 필요한 실패
            return False, ('정지 응답 없음 · 장비 상태 확인 필요' if stop_sent
                           else f'시간 초과 ({timeout:.0f}s) · Isaac 응답 없음 · 장비 상태 확인 필요')
        word, _, note = result.partition(' ')
        return word == 'ok', note                # Isaac 이 "fail stopped" 를 보낸 경우만 note == 'stopped'

    def _on_result(self, msg: String):
        cid, _, rest = msg.data.strip().partition(' ')
        word, _, note = rest.partition(' ')
        with self._lock:
            slot = self._waiting.get(cid)
            if slot is None:
                return                           # 끝난 id · 다른 세션
            if word == 'phase':
                fb = EquipmentTask.Feedback()
                fb.phase = note
                slot[2].publish_feedback(fb)
                return
            slot[1] = rest
            slot[0].set()
        self.get_logger().info(f'← Isaac: {msg.data}')


def main():
    rclpy.init()
    node = EquipmentBridge()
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
