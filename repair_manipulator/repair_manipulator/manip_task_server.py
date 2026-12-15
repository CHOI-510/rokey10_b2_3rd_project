"""ManipTask → /robotN/arm_cmd 번역 서버. 로봇 namespace 안에서 뜬다 → /robotN/manip_task

pick_place_server 와 같은 규칙: "<세션>-<번호>" id · stop · 결과(/robotN/arm_result). 실행부(Isaac · 지환 팔)가
같은 arm_cmd 형식으로 처리하는 것이 약속이다.

  arm_cmd    : "<id> <skill> <item> <location>"   |  "<id> stop"
  arm_result : "<id> ok [품목,품목…]"  |  "<id> fail <CODE> [이유]"
               CODE ∈ NOT_FOUND TABLE_FULL NO_ITEMS UNSUPPORTED FAILED  (그 밖의 값은 FAILED)
카메라: 새 토픽을 만들지 않는다. 손목 wrist_cam/observe(Bool)를 MANIPULATION 동안 켜 두고
wrist_cam/rgb 수신 여부를 feedback.camera_ready 로 알린다.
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
from rclpy.qos import qos_profile_sensor_data
from repair_interfaces.action import ManipTask
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from repair_common import names

from .manip_codec import arm_command, parse_result

class ManipTaskServer(Node):
    def __init__(self):
        super().__init__('manip_task_server')
        self.declare_parameter('timeout', 240.0)
        self.declare_parameter('stop_timeout', 20.0)   # 관제 manip 호출 270 s > timeout 240 + stop 20 (정지 응답을 관제가 받게)
        cb = ReentrantCallbackGroup()
        self._ids = itertools.count(1)
        self._session = f'{(int(time.time()) ^ os.getpid()) & 0xffff:04x}'
        self._lock = threading.Lock()
        self._waiting = {}
        self._busy = False
        self._rgb_at = 0.0
        self._pub = self.create_publisher(String, names.ARM_CMD, 10)
        self._observe = self.create_publisher(Bool, names.ISAAC_WRIST_OBSERVE, 10)
        self.create_subscription(String, names.ARM_RESULT, self._on_result, 10, callback_group=cb)
        self.create_subscription(Image, names.ISAAC_WRIST_RGB, self._on_rgb, qos_profile_sensor_data, callback_group=cb)
        self._server = ActionServer(self, ManipTask, names.MANIP_TASK, execute_callback=self._execute,
                                    goal_callback=self._on_goal,
                                    cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)

    def _on_rgb(self, _msg):
        self._rgb_at = time.monotonic()

    def _camera_ready(self) -> bool:
        return time.monotonic() - self._rgb_at < 1.0

    def _on_goal(self, _goal):
        with self._lock:
            if self._busy:
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        g, res = gh.request, ManipTask.Result()
        try:
            self._observe.publish(Bool(data=True))
            ok, res.code, res.items, res.message, res.stopped = self._send(gh, g)
        finally:
            self._observe.publish(Bool(data=False))
            with self._lock:
                self._busy = False
        res.success = ok
        if gh.is_cancel_requested:
            res.code = 'CANCELED'
            gh.canceled()
        elif ok:
            gh.succeed()
        else:
            gh.abort()
        return res

    def _send(self, gh, g):
        if gh.is_cancel_requested:
            return False, 'CANCELED', [], 'stopped', True
        cid = f'{self._session}-{next(self._ids)}'
        ev = threading.Event()
        with self._lock:
            self._waiting[cid] = [ev, '']
        self._pub.publish(String(data=arm_command(cid, g.skill, g.item, g.location)))
        timeout, waited, stop_sent = float(self.get_parameter('timeout').value), 0.0, False
        fb = ManipTask.Feedback()
        while not ev.wait(0.2):
            waited += 0.2
            fb.phase, fb.camera_ready = g.skill, self._camera_ready()
            gh.publish_feedback(fb)
            if gh.is_cancel_requested:
                self._pub.publish(String(data=f'{cid} stop'))
                stop_sent = True
                ev.wait(float(self.get_parameter('stop_timeout').value))
                break
            if waited > timeout:            # 실행 시간 초과 → 팔이 계속 움직이지 않게 stop 후 짧게 정지 확인
                self._pub.publish(String(data=f'{cid} stop'))
                stop_sent = True
                ev.wait(float(self.get_parameter('stop_timeout').value))
                break
        with self._lock:
            _, text = self._waiting.pop(cid)
        if not text:        # 응답 없음 → 정지 미확인 (관제는 팔 상태 불확실로 처리)
            return False, 'FAILED', [], ('stop_unconfirmed' if stop_sent else 'timeout'), False
        ok, code, items, msg = parse_result(text)
        stopped = msg not in ('stop_unconfirmed', 'stop_home_failed', 'home_failed')
        return ok, code, items, msg, stopped

    def _on_result(self, msg: String):
        cid, _, result = msg.data.strip().partition(' ')
        with self._lock:
            slot = self._waiting.get(cid)
            if slot is None:
                return
            slot[1] = result
            slot[0].set()


def main():
    rclpy.init()
    node = ManipTaskServer()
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
