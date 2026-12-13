"""Forward MoveTo to Nav2 and verify the final pose with terminal alignment."""

import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_common import names
from repair_interfaces.action import MoveTo
from tf2_ros import TransformException

from .terminal_alignment import TerminalAlignment


def wait_for_result(future, goal, timeout):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not goal.is_cancel_requested and time.monotonic() < deadline:
        if future.done():
            try:
                return future.result()
            except Exception as error:
                raise RuntimeError(f"Nav2 action request failed: {error}") from error
        time.sleep(0.02)
    raise RuntimeError("Canceled or timed out while waiting for Nav2")


class MoveToServer(Node):
    def __init__(self):
        super().__init__('move_to_server')
        self._motion_slot = threading.Lock()
        self._alignment = TerminalAlignment(self)
        group = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, names.NAV2_ACTION, callback_group=group)
        self._encounter = None
        if self.declare_parameter('encounter_yield', False).value:
            from .encounter_move import EncounterMove

            self._encounter = EncounterMove(self, self.nav, group, wait_for_result)
        self._server = ActionServer(
            self, MoveTo, names.MOVE_TO, execute_callback=self._execute,
            goal_callback=self._accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )

    def _accept(self, goal):
        if not all(map(math.isfinite, (goal.x, goal.y, goal.yaw))):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT if self._motion_slot.acquire(blocking=False) else GoalResponse.REJECT

    def _cancel_approach(self, submission):
        try:
            handle = submission.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
                # Keep exclusive ownership until the old Nav2 goal actually ends.
                handle.get_result_async().add_done_callback(lambda _: self._motion_slot.release())
                return
        except Exception as error:
            self.get_logger().warning(f"Failed to cancel Nav2 goal: {error}")
        self._motion_slot.release()

    def _execute(self, goal_handle):
        target = goal_handle.request
        result = MoveTo.Result()
        submission = None
        try:
            if not self.nav.wait_for_server(timeout_sec=5.0):
                raise RuntimeError("Nav2 navigate_to_pose server is unavailable")
            if goal_handle.is_cancel_requested:
                raise RuntimeError("MoveTo canceled before Nav2 approach")

            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = target.x
            goal.pose.pose.position.y = target.y
            goal.pose.pose.orientation.z = math.sin(target.yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(target.yaw / 2.0)

            if self._encounter is not None:
                self._encounter.approach(goal_handle, goal)
            else:
                submission = self.nav.send_goal_async(goal)
                nav_goal = wait_for_result(submission, goal_handle, 5.0)
                if not nav_goal.accepted:
                    raise RuntimeError("Nav2 rejected the approach goal")
                approach = wait_for_result(nav_goal.get_result_async(), goal_handle, 240.0)
                submission = None
                if approach.status != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError(f"Nav2 approach ended with status {approach.status}")

            self._alignment.settle(goal_handle, goal.pose.pose)
            if goal_handle.is_cancel_requested:
                raise RuntimeError("MoveTo canceled during terminal alignment")
            goal_handle.succeed()
            result.success = True
        except (RuntimeError, TransformException) as error:
            self.get_logger().warning(str(error))
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
        finally:
            if self._encounter is not None:
                submission, self._encounter.pending = self._encounter.pending, None
            try:
                self._alignment.stop()
            finally:
                if submission is None:
                    self._motion_slot.release()
                else:
                    submission.add_done_callback(self._cancel_approach)
        return result


def main():
    rclpy.init()
    node = MoveToServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
