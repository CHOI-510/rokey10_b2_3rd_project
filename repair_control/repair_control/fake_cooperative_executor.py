"""협동 운반 액션 프로토콜을 재현하는 Fake. 로봇에 명령을 발행하지 않는다."""
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import CooperativeTransport

from repair_common.names import COOPERATIVE_TRANSPORT

from .isaac_cooperative_report import diagnostic_result

Feedback = CooperativeTransport.Feedback
PHASES = (Feedback.GATHERING, Feedback.TRANSPORTING, Feedback.SEATING,
          Feedback.RETREATING, Feedback.RETURNING)


class FakeCooperativeExecutor(Node):
    def __init__(self):
        super().__init__('fake_cooperative_executor')
        self.declare_parameter('phase_sec', 0.5)
        self.declare_parameter('legacy_isaac_report', False)
        self.declare_parameter('fail_robot', '')
        self.declare_parameter('leader_stop_sec', 0.0)
        self.declare_parameter('follower_stop_sec', 0.0)
        self._lock = threading.Lock()
        self._busy = False
        self.server = ActionServer(
            self, CooperativeTransport, COOPERATIVE_TRANSPORT, execute_callback=self.execute,
            goal_callback=self.admit, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def admit(self, goal):
        with self._lock:
            if (self._busy or not all((goal.task_id, goal.leader_id, goal.follower_id,
                                       goal.pickup_location, goal.receiving_location,
                                       goal.leader_home, goal.follower_home))
                    or goal.leader_id == goal.follower_id):
                return GoalResponse.REJECT
            self._busy = True
            return GoalResponse.ACCEPT

    def execute(self, handle):
        try:
            return self._execute(handle)
        finally:
            with self._lock:
                self._busy = False

    def _execute(self, handle):
        phase_sec, fail_robot, leader_delay, follower_delay = (
            p.value for p in self.get_parameters(
                ['phase_sec', 'fail_robot', 'leader_stop_sec', 'follower_stop_sec']))
        goal = handle.request
        at_pickup = True
        for phase in PHASES:
            if handle.is_cancel_requested:
                break
            if phase == Feedback.TRANSPORTING:
                at_pickup = False
            handle.publish_feedback(Feedback(phase=phase))
            end = time.monotonic() + phase_sec
            while rclpy.ok() and not handle.is_cancel_requested and time.monotonic() < end:
                time.sleep(0.02)
            if phase == Feedback.TRANSPORTING and fail_robot in (goal.leader_id, goal.follower_id):
                break
        else:
            if rclpy.ok() and not handle.is_cancel_requested:
                if self.get_parameter('legacy_isaac_report').value:
                    result = diagnostic_result({
                        'run_id': goal.task_id,
                        'verdict': 'PASS',
                        'place_metrics': {'placed_ok': True},
                        'wheel_zero_targets_sent': {'robot1_leader': True, 'robot2_follower': True},
                    }, run_id=goal.task_id, exit_code=0)
                    handle.abort()
                    return result
                handle.succeed()
                return CooperativeTransport.Result(
                    success=True, message='Fake 안착·퇴각·복귀 완료',
                    leader_stopped=True, follower_stopped=True, returned_home=True)

        started = time.monotonic()
        self.get_logger().info(f'{goal.task_id}: Fake 양쪽 정지 요청')
        while rclpy.ok():
            elapsed = time.monotonic() - started
            leader_stopped, follower_stopped = elapsed >= leader_delay, elapsed >= follower_delay
            handle.publish_feedback(Feedback(phase=Feedback.STOPPING,
                                             leader_stopped=leader_stopped, follower_stopped=follower_stopped))
            if leader_stopped and follower_stopped:
                if handle.is_cancel_requested:
                    handle.canceled()
                    message = 'Fake 취소 · 양쪽 정지 확인'
                else:
                    handle.abort()
                    message = f'Fake {fail_robot} 실패 · 양쪽 정지 확인'
                return CooperativeTransport.Result(message=message, leader_stopped=True, follower_stopped=True,
                                                   stock_at_pickup=at_pickup)
            time.sleep(0.05)
        return CooperativeTransport.Result(message='Fake 실행기 종료')


def main():
    rclpy.init()
    node = FakeCooperativeExecutor()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        executor.shutdown()
        node.destroy_node()
