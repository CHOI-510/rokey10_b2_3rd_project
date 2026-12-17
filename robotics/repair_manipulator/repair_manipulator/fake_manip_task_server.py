"""가짜 ManipTask 서버 (fake_all) · /robotN/manip_task. fake 성공은 실제 완료가 아니다.

파라미터: duration(기본 1.0) · fail_codes — "skill=CODE,skill=CODE" 로 해당 skill 의 결과를 강제 (예: table_place=TABLE_FULL)
table_scan 은 fake_scan_items(쉼표 · 기본 빈 목록 = NO_ITEMS 성공) 를 돌려준다. 관제가 /robotN/wrist_cam/observe 를 켜면 camera_ready=true.
"""
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import ManipTask

from repair_common import names

from .manip_codec import forced_code


class FakeManipTask(Node):
    def __init__(self):
        super().__init__('fake_manip_task_server')
        self.declare_parameter('duration', 1.0)
        self.declare_parameter('fail_codes', '')
        self.declare_parameter('fake_scan_items', '')
        self._server = ActionServer(
            self, ManipTask, names.MANIP_TASK, execute_callback=self._execute,
            goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def _execute(self, gh):
        g, res = gh.request, ManipTask.Result()
        self.get_logger().info(f'[fake] {g.skill} {g.item} @ {g.location}')
        end, fb = time.monotonic() + float(self.get_parameter('duration').value), ManipTask.Feedback()
        fb.phase, fb.camera_ready = g.skill, True
        while time.monotonic() < end:
            if gh.is_cancel_requested:
                res.code, res.stopped, res.message = 'CANCELED', True, 'stopped'
                gh.canceled()
                return res
            gh.publish_feedback(fb)
            time.sleep(0.1)
        code = forced_code(self.get_parameter('fail_codes').value, g.skill)
        if g.skill == 'table_scan' and not code:
            res.items = [i for i in str(self.get_parameter('fake_scan_items').value).split(',') if i]
            code = 'OK' if res.items else 'NO_ITEMS'
        code = code or 'OK'
        if g.skill == 'cleanup_pick' and code == 'OK':
            items = str(self.get_parameter('fake_scan_items').value).split(',')
            if g.item in items:
                items.remove(g.item)
                self.set_parameters([Parameter('fake_scan_items', value=','.join(items))])
        res.code, res.stopped = code, True
        res.success = code in ('OK', 'NO_ITEMS')
        (gh.succeed if res.success else gh.abort)()
        return res


def main():
    rclpy.init()
    node = FakeManipTask()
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
