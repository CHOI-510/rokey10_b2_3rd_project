"""Forward MoveTo to Nav2 and verify the final pose with terminal alignment."""

import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from pathlib import Path
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from repair_common import names
from repair_interfaces.action import MoveTo
from tf2_ros import TransformException

from .move_to_mode import MOVE_TO_MODES
from .charge_return import ChargeRoute, charge_waypoint, plan_route_waypoints
from .terminal_alignment import TerminalAlignment


def wait_for_result(future, goal, timeout, check=None, stop_when=None):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not goal.is_cancel_requested and time.monotonic() < deadline:
        if check is not None:
            check()
        if stop_when is not None and stop_when():
            return None
        if future.done():
            try:
                return future.result()
            except Exception as error:
                raise RuntimeError(f"Nav2 action request failed: {error}") from error
        time.sleep(0.02)
    raise RuntimeError("Canceled or timed out while waiting for Nav2")


def _make_nav_goal(node, x: float, y: float, yaw: float) -> NavigateToPose.Goal:
    """Construct a map-frame NavigateToPose goal at the given coordinates."""
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = float(x)
    goal.pose.pose.position.y = float(y)
    goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
    goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return goal


def _run_nav_goal(nav, nav_goal, goal_handle, timeout, check, holder, rejected_msg, failed_prefix):
    """Send a single NavigateToPose goal and verify completion within timeout."""
    holder[0] = nav.send_goal_async(nav_goal)
    nav_goal_handle = wait_for_result(holder[0], goal_handle, 5.0, check)
    if not nav_goal_handle.accepted:
        raise RuntimeError(rejected_msg)
    approach = wait_for_result(nav_goal_handle.get_result_async(), goal_handle, timeout, check)
    holder[0] = None
    if approach.status != GoalStatus.STATUS_SUCCEEDED:
        raise RuntimeError(f"{failed_prefix} {approach.status}")


def _run_corridor_waypoint(server, wx, wy, wyaw, radius, goal_handle, timeout, check, holder):
    """Drive a single corridor avoidance leg and advance early once inside radius."""
    try:
        est = server._alignment.estimated_pose()
        cx, cy = float(est[0]), float(est[1])
        if math.isfinite(cx) and math.isfinite(cy) and math.hypot(cx - wx, cy - wy) <= radius:
            return
    except (RuntimeError, TransformException, TypeError, ValueError, IndexError):
        pass

    passed = threading.Event()
    nav_goal = _make_nav_goal(server, wx, wy, wyaw)

    def on_feedback(message):
        try:
            pose = message.feedback.current_pose
            if pose.header.frame_id != 'map':
                return
            px = float(pose.pose.position.x)
            py = float(pose.pose.position.y)
        except (AttributeError, TypeError, ValueError):
            return
        if math.isfinite(px) and math.isfinite(py) and math.hypot(px - wx, py - wy) <= radius:
            passed.set()

    def stop_when():
        if passed.is_set():
            return True
        try:
            est = server._alignment.estimated_pose()
            px, py = float(est[0]), float(est[1])
            if math.isfinite(px) and math.isfinite(py) and math.hypot(px - wx, py - wy) <= radius:
                passed.set()
                return True
        except (RuntimeError, TransformException, TypeError, ValueError, IndexError):
            pass
        return False

    holder[0] = server.nav.send_goal_async(nav_goal, feedback_callback=on_feedback)
    nav_goal_handle = wait_for_result(holder[0], goal_handle, 5.0, check)
    if not nav_goal_handle.accepted:
        raise RuntimeError('Nav2 rejected corridor waypoint goal')
    result_future = nav_goal_handle.get_result_async()
    approach = wait_for_result(result_future, goal_handle, timeout, check, stop_when=stop_when)
    if approach is None:
        try:
            cancel_future = nav_goal_handle.cancel_goal_async()
            wait_for_result(cancel_future, goal_handle, 5.0, check)
            wait_for_result(result_future, goal_handle, 5.0, check)
        except RuntimeError:
            if goal_handle.is_cancel_requested:
                raise
        holder[0] = None
        server.get_logger().info(
            f'Corridor waypoint ({wx:.2f}, {wy:.2f}) passed within {radius:.2f} m; advancing'
        )
        return
    holder[0] = None
    if approach.status != GoalStatus.STATUS_SUCCEEDED and not stop_when():
        raise RuntimeError(f'Corridor waypoint ended with status {approach.status}')


def _run_waypoint_route(server, route, goal_handle, timeout, check, holder):
    """Execute a ChargeRoute through Nav2 and confirm all required waypoints passed."""
    holder[0] = server.nav_through.send_goal_async(route.goal(), feedback_callback=route.feedback)
    nav_goal = wait_for_result(holder[0], goal_handle, 5.0, check)
    if not nav_goal.accepted:
        raise RuntimeError('Nav2 rejected waypoint route')
    approach = wait_for_result(nav_goal.get_result_async(), goal_handle, timeout, check)
    holder[0] = None
    if not route.passed():
        try:
            end_xy = server._alignment.estimated_pose()[:2]
            route.mark_if_near(float(end_xy[0]), float(end_xy[1]))
        except (RuntimeError, TransformException):
            pass
    if approach.status != GoalStatus.STATUS_SUCCEEDED or not route.passed():
        raise RuntimeError('Waypoint route failed or waypoint passage was not observed')


class MoveToServer(Node):
    def __init__(self):
        super().__init__('move_to_server')
        self._motion_slot = threading.Lock()
        self._alignment = TerminalAlignment(self)
        group = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, names.NAV2_ACTION, callback_group=group)
        self.nav_through = ActionClient(self, NavigateThroughPoses, names.NAV2_THROUGH_ACTION, callback_group=group)
        self._gate = None
        sensor = self.declare_parameter('sensor_odom', False).value
        if self.declare_parameter('drive_gate', False).value or sensor:
            from .drive_gate import DriveGate
            self._gate = DriveGate(self, self._alignment.buffer, sensor)
        if self.declare_parameter('stock_retreat', False).value and self._gate is not None:
            self._gate.enable_stock_retreat()
        self._encounter = None
        if self.declare_parameter('encounter_yield', False).value:
            if sensor:
                raise ValueError('Sensor drive does not support encounter_yield')
            from .encounter_move import EncounterMove

            self._encounter = EncounterMove(self, self.nav, group, wait_for_result)

        self._local_escape = None
        if self.declare_parameter('isolated_local_escape', False).value:
            if not sensor or self._encounter is not None or self.get_namespace() not in ('/robot1', '/robot2', '/robot3'):
                raise ValueError('Isolated local escape requires sensor drive on robot1, robot2 or robot3 without encounter_yield')
            from .local_escape import LocalEscape, require_protected_body

            body = self.declare_parameter(
                'isolated_escape_body_bounds', Parameter.Type.DOUBLE_ARRAY).value
            require_protected_body(body)
            self._gate.enable_escape_channel()
            front_extension = (self.declare_parameter('escape_forward_extension_m', 0.0).value
                               if self.get_namespace() == '/robot3' else 0.0)
            self._local_escape = LocalEscape(
                self, self._alignment, self._gate, self.nav, wait_for_result,
                authorize=lambda _sweep: True,  # The standalone trial owns its whole scene.
                callback_group=group, front_extension=front_extension,
            )

        self._recovery = None

        if self.declare_parameter(
            "terminal_recovery", False
        ).value:
            if not sensor or not self._alignment.refine:
                raise ValueError(
                    "Recovery requires sensor scan refinement"
                )

            from .terminal_recovery import TerminalRecovery
            self._recovery = TerminalRecovery(
                self, self._alignment, group
            )

        self._server = ActionServer(
            self, MoveTo, names.MOVE_TO, execute_callback=self._execute,
            goal_callback=self._accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )

    def _accept(self, goal):
        if goal.mode not in MOVE_TO_MODES or not all(map(math.isfinite, (goal.x, goal.y, goal.yaw))):
            return GoalResponse.REJECT
        if not self._motion_slot.acquire(blocking=False):
            return GoalResponse.REJECT
        if self._gate and not self._gate.begin():
            self._motion_slot.release()
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _release_motion(self, _future=None):
        if self._gate:
            self._gate.end()
        self._motion_slot.release()

    def _nav_ended(self, future):
        try:
            if future.result().status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                                           GoalStatus.STATUS_ABORTED):
                self._release_motion()
                return
        except Exception as error:
            self.get_logger().warning(f"Unable to confirm Nav2 termination: {error}")
        if self._gate:
            self.get_logger().error("Drive held until restart: Nav2 termination unconfirmed")
        else:
            self._release_motion()

    def _cancel_approach(self, submission):
        try:
            handle = submission.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
                # Keep exclusive ownership until the old Nav2 goal actually ends.
                handle.get_result_async().add_done_callback(self._nav_ended)
                return
        except Exception as error:
            self.get_logger().warning(f"Failed to cancel Nav2 goal: {error}")
            if self._gate:
                self.get_logger().error("Drive held until restart: Nav2 cancellation unconfirmed")
                return
        self._release_motion()

    def _execute(self, goal_handle):
        target = goal_handle.request
        result = MoveTo.Result()
        submission_holder = [None]
        check = self._gate.require_healthy if self._gate else None
        try:
            if not self.nav.wait_for_server(timeout_sec=5.0):
                raise RuntimeError("Nav2 navigate_to_pose server is unavailable")
            if goal_handle.is_cancel_requested:
                raise RuntimeError("MoveTo canceled before Nav2 approach")

            if check:
                check()
            goal = _make_nav_goal(self, target.x, target.y, target.yaw)

            current_xy = None
            try:
                est = self._alignment.estimated_pose()
                cand = (float(est[0]), float(est[1]))
                if all(math.isfinite(v) for v in cand):
                    current_xy = cand
            except (RuntimeError, TransformException, TypeError, ValueError, IndexError):
                current_xy = None
            try:
                waypoints, is_charge_route = plan_route_waypoints(target, current_xy)
            except (KeyError, TypeError, ValueError, OSError) as error:
                raise RuntimeError(f'Waypoint route configuration unavailable: {error}') from error
            route = None
            if waypoints and self._encounter is None and self._local_escape is None:
                if is_charge_route:
                    corridor_wps = waypoints[:-1]
                    cx, cy, cyaw, cr = waypoints[-1]
                    for wx, wy, wyaw, wr in corridor_wps:
                        _run_corridor_waypoint(
                            self, wx, wy, wyaw, wr, goal_handle, 600.0, check, submission_holder,
                        )
                    try:
                        est = self._alignment.estimated_pose()
                        cand = (float(est[0]), float(est[1]))
                        if all(math.isfinite(v) for v in cand):
                            current_xy = cand
                    except (RuntimeError, TransformException, TypeError, ValueError, IndexError):
                        pass
                    near_wait = (
                        current_xy is not None
                        and math.hypot(current_xy[0] - cx, current_xy[1] - cy) <= cr
                    )
                    if not near_wait:
                        wait_goal = _make_nav_goal(self, cx, cy, cyaw)
                        _run_nav_goal(
                            self.nav, wait_goal, goal_handle, 600.0, check, submission_holder,
                            'Nav2 rejected charger staging goal',
                            'Charger staging ended with status',
                        )
                    goal.pose.header.stamp = self.get_clock().now().to_msg()
                    _run_nav_goal(
                        self.nav, goal, goal_handle, 240.0, check, submission_holder,
                        'Nav2 rejected the approach goal',
                        'Nav2 approach ended with status',
                    )
                else:
                    for wx, wy, wyaw, wr in waypoints:
                        _run_corridor_waypoint(
                            self, wx, wy, wyaw, wr, goal_handle, 600.0, check, submission_holder,
                        )
                    goal.pose.header.stamp = self.get_clock().now().to_msg()
                    _run_nav_goal(
                        self.nav, goal, goal_handle, 600.0, check, submission_holder,
                        'Nav2 rejected the approach goal',
                        'Nav2 approach ended with status',
                    )
            elif waypoints:
                if not self.nav_through.wait_for_server(timeout_sec=5.0):
                    raise RuntimeError('Nav2 navigate_through_poses server is unavailable')
                bt_name = 'charge_return.xml' if is_charge_route else 'corridor_waypoints.xml'
                tree = Path(get_package_share_directory('repair_navigation')) / 'behavior_trees' / bt_name
                if not tree.is_file():
                    raise RuntimeError(f'Waypoint behavior tree is unavailable: {bt_name}')
                route = ChargeRoute(
                    self, waypoints, goal.pose, str(tree),
                    requires_final_settle=is_charge_route,
                )
                if current_xy is not None:
                    route.mark_if_near(float(current_xy[0]), float(current_xy[1]))
                if self._encounter is not None:
                    self._encounter.approach(goal_handle, goal, route, self.nav_through)
                elif self._local_escape is not None:
                    self._local_escape.approach_through(goal_handle, self.nav_through, route, check)
                else:
                    _run_waypoint_route(self, route, goal_handle, 600.0, check, submission_holder)
            elif self._encounter is not None:
                self._encounter.approach(goal_handle, goal)
            elif self._local_escape is not None:
                self._local_escape.approach(goal_handle, goal, check)
            else:
                _run_nav_goal(
                    self.nav, goal, goal_handle, 600.0, check, submission_holder,
                    'Nav2 rejected the approach goal',
                    'Nav2 approach ended with status',
                )

            if is_charge_route or (route is not None and route.requires_final_settle) or target.mode in ('', 'FINAL'):
                try:
                    self._alignment.settle(
                        goal_handle, goal.pose.pose, check
                    )
                except RuntimeError as error:
                    message = str(error)

                    recoverable = (
                        message.startswith(
                            "Pose is outside the terminal correction envelope"
                        )
                        or (
                            message.startswith("Terminal pose unavailable")
                            and any(s in message for s in (
                                "Too few scan-to-map correspondences",
                                "LiDAR registration rejected"
                            ))
                        )
                    )

                    if self._recovery is None or not recoverable:
                        raise

                    self.get_logger().warning(
                        f"Automatic recovery: {error}"
                    )

                    self._recovery.run(goal_handle, check)

                    if check:
                        check()

                    if goal_handle.is_cancel_requested:
                        raise RuntimeError("Recovery canceled")

                    goal.pose.header.stamp = (
                        self.get_clock().now().to_msg()
                    )

                    submission_holder[0] = self.nav.send_goal_async(goal)

                    nav_goal = wait_for_result(
                        submission_holder[0], goal_handle, 5.0, check
                    )

                    if not nav_goal.accepted:
                        raise RuntimeError("Retry rejected")
                    self.get_logger().info("Automatic reapproach accepted")

                    approach = wait_for_result(
                        nav_goal.get_result_async(),
                        goal_handle, 240.0, check
                    )

                    submission_holder[0] = None

                    if approach.status != GoalStatus.STATUS_SUCCEEDED:
                        raise RuntimeError("Retry navigation failed")

                    self._alignment.settle(
                        goal_handle, goal.pose.pose, check
                    )
            elif target.mode == 'WAIT':
                self._alignment.wait_until_stopped(goal_handle, check)
            if check:
                check()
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
            submission = submission_holder[0]
            if self._encounter is not None:
                submission, self._encounter.pending = self._encounter.pending, None
            elif self._local_escape is not None and self._local_escape.pending is not None:
                submission, self._local_escape.pending = self._local_escape.pending, None
            try:
                if self._gate:
                    self._gate.stop()
                self._alignment.stop()
            finally:
                if submission is None:
                    self._release_motion()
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
