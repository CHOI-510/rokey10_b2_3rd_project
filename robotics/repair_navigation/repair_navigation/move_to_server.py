"""Forward MoveTo to Nav2 and verify the final pose with terminal alignment."""

from copy import deepcopy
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
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_common import names
from repair_interfaces.action import MoveTo
from std_msgs.msg import String
from tf2_ros import TransformException

from .move_to_mode import MOVE_TO_MODES
from .charge_return import ChargeRoute, route_waypoints
from repair_common.config_loader import load_locations, load_timing, location_xyyaw
from .terminal_alignment import TerminalAlignment


def wait_for_result(future, goal, timeout, check=None):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not goal.is_cancel_requested and time.monotonic() < deadline:
        if check is not None:
            check()
        if future.done():
            try:
                return future.result()
            except Exception as error:
                raise RuntimeError(f"Nav2 action request failed: {error}") from error
        time.sleep(0.02)
    raise RuntimeError("Canceled or timed out while waiting for Nav2")


def _approach_single_pose(server, goal_handle, goal, accept_timeout, action_timeout, check):
    if server._encounter is not None:
        server._encounter.approach(goal_handle, goal, check=check)
        return None
    if server._local_escape is not None:
        server._local_escape.approach(goal_handle, goal, check)
        return None
    submission = server.nav.send_goal_async(goal)
    nav_goal = wait_for_result(submission, goal_handle, accept_timeout, check)
    if not nav_goal.accepted:
        raise RuntimeError("Nav2 rejected the approach goal")
    approach = wait_for_result(nav_goal.get_result_async(), goal_handle, action_timeout, check)
    if approach.status != GoalStatus.STATUS_SUCCEEDED:
        raise RuntimeError(f"Nav2 approach ended with status {approach.status}")
    return None


class MoveToServer(Node):
    def __init__(self):
        super().__init__('move_to_server')
        self._motion_slot = threading.Lock()
        self._alignment = TerminalAlignment(self)
        group = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, names.NAV2_ACTION, callback_group=group)
        self.nav_through = ActionClient(self, NavigateThroughPoses, names.NAV2_THROUGH_ACTION, callback_group=group)
        self._controller_selector = self.create_publisher(
            String, 'controller_selector', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self._select_controller('FollowPath')
        self._gate = None
        sensor = self.declare_parameter('sensor_odom', False).value
        if self.declare_parameter('drive_gate', False).value or sensor:
            from .drive_gate import DriveGate
            self._gate = DriveGate(self, self._alignment.buffer, sensor)
        if self.declare_parameter('stock_retreat', False).value and self._gate is not None:
            self._gate.enable_stock_retreat()
        self._encounter = None
        self._local_escape = None
        if self.declare_parameter('isolated_local_escape', False).value:
            if not sensor or self.get_namespace() not in ('/robot1', '/robot2', '/robot3'):
                raise ValueError('Isolated local escape requires sensor drive on robot1, robot2 or robot3')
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
        if self.declare_parameter('encounter_yield', False).value:
            from .encounter_move import EncounterMove

            self._encounter = EncounterMove(
                self, self.nav, group, wait_for_result, local_escape=self._local_escape, gate=self._gate)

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

    def _select_controller(self, controller_id: str) -> None:
        pub = getattr(self, '_controller_selector', None)
        if pub is not None:
            pub.publish(String(data=controller_id))

    def _run_waypoint_leg(self, goal_handle, goal, waypoints, dest_pose, tree_name, radius, accept_timeout, action_timeout, check):
        if not self.nav_through.wait_for_server(timeout_sec=accept_timeout):
            raise RuntimeError('Nav2 navigate_through_poses server is unavailable')
        tree = Path(get_package_share_directory('repair_navigation')) / 'behavior_trees' / tree_name
        if not tree.is_file():
            raise RuntimeError('Waypoint behavior tree is unavailable')
        route = ChargeRoute(self, waypoints, dest_pose, str(tree), radius=radius)
        if self._encounter is not None:
            self._encounter.approach(goal_handle, goal, route, self.nav_through, check)
        elif self._local_escape is not None:
            self._local_escape.approach_through(goal_handle, self.nav_through, route, check)
        else:
            submission = self.nav_through.send_goal_async(route.goal(), feedback_callback=route.feedback)
            nav_goal = wait_for_result(submission, goal_handle, accept_timeout, check)
            if not nav_goal.accepted:
                raise RuntimeError('Nav2 rejected waypoint route')
            approach = wait_for_result(nav_goal.get_result_async(), goal_handle, action_timeout, check)
            if approach.status != GoalStatus.STATUS_SUCCEEDED or not route.passed():
                raise RuntimeError('Waypoint route failed or waypoint passage was not observed')
        return route

    def _execute(self, goal_handle):
        target = goal_handle.request
        result = MoveTo.Result()
        submission = None
        check = self._gate.require_healthy if self._gate else None
        try:
            move_timing = load_timing()['move_to']
            accept_timeout = float(move_timing['accept_s'])
            action_timeout = float(move_timing['action_s'])
            if not self.nav.wait_for_server(timeout_sec=accept_timeout):
                raise RuntimeError("Nav2 navigate_to_pose server is unavailable")
            if goal_handle.is_cancel_requested:
                raise RuntimeError("MoveTo canceled before Nav2 approach")

            if check:
                check()
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = target.x
            goal.pose.pose.position.y = target.y
            goal.pose.pose.orientation.z = math.sin(target.yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(target.yaw / 2.0)

            try:
                locs = load_locations()
                waypoints, is_charge = route_waypoints(target, self._alignment.estimated_pose(refine=False), locs)
            except (KeyError, TypeError, ValueError, OSError) as error:
                raise RuntimeError(f'Waypoint route configuration unavailable: {error}') from error
            route = None
            if waypoints and not is_charge:
                depart_waits = {
                    tuple(round(v, 3) for v in location_xyyaw(locs, f'{c}_wait'))
                    for c in ('charge_A', 'charge_B', 'charge_C')
                    if f'{c}_wait' in locs.get('locations', {})
                }
                if tuple(round(v, 3) for v in waypoints[0]) in depart_waits:
                    wp = waypoints.pop(0)
                    wp_dest = deepcopy(goal.pose)
                    wp_dest.pose.position.x, wp_dest.pose.position.y = wp[0], wp[1]
                    wp_dest.pose.orientation.z = math.sin(wp[2] / 2.0)
                    wp_dest.pose.orientation.w = math.cos(wp[2] / 2.0)
                    wp_goal = deepcopy(goal)
                    wp_goal.pose = wp_dest
                    _approach_single_pose(self, goal_handle, wp_goal, accept_timeout, action_timeout, check)
            if waypoints:
                if is_charge:
                    if len(waypoints) >= 2 and waypoints[-2][:2] == (-2.0, -5.6):
                        for wp in waypoints[:-2]:
                            wp_dest = deepcopy(goal.pose)
                            wp_dest.pose.position.x, wp_dest.pose.position.y = wp[0], wp[1]
                            wp_dest.pose.orientation.z = math.sin(wp[2] / 2.0)
                            wp_dest.pose.orientation.w = math.cos(wp[2] / 2.0)
                            wp_goal = deepcopy(goal)
                            wp_goal.pose = wp_dest
                            _approach_single_pose(self, goal_handle, wp_goal, accept_timeout, action_timeout, check)
                        wait_wp = waypoints[-1]
                        wait_dest = deepcopy(goal.pose)
                        wait_dest.pose.position.x, wait_dest.pose.position.y = wait_wp[0], wait_wp[1]
                        wait_dest.pose.orientation.z = math.sin(wait_wp[2] / 2.0)
                        wait_dest.pose.orientation.w = math.cos(wait_wp[2] / 2.0)
                        wait_goal = deepcopy(goal)
                        wait_goal.pose = wait_dest
                        self._run_waypoint_leg(
                            goal_handle, wait_goal, [waypoints[-2]], wait_dest,
                            'charge_return.xml', 1.45,
                            accept_timeout, action_timeout, check,
                        )
                    else:
                        for wp in waypoints:
                            wp_dest = deepcopy(goal.pose)
                            wp_dest.pose.position.x, wp_dest.pose.position.y = wp[0], wp[1]
                            wp_dest.pose.orientation.z = math.sin(wp[2] / 2.0)
                            wp_dest.pose.orientation.w = math.cos(wp[2] / 2.0)
                            wp_goal = deepcopy(goal)
                            wp_goal.pose = wp_dest
                            _approach_single_pose(self, goal_handle, wp_goal, accept_timeout, action_timeout, check)
                    waypoints = [waypoints[-1]]
                    self._select_controller('FollowPathReverse')
                    time.sleep(0.05)
                bt_name = 'charge_return.xml'
                wp_radius = 0.95 if is_charge else 1.45
                try:
                    route = self._run_waypoint_leg(
                        goal_handle, goal, waypoints, goal.pose,
                        bt_name, wp_radius,
                        accept_timeout, action_timeout, check,
                    )
                finally:
                    if is_charge:
                        self._select_controller('FollowPath')
            else:
                submission = _approach_single_pose(self, goal_handle, goal, accept_timeout, action_timeout, check)

            if is_charge or target.mode in ('', 'FINAL'):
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

                    submission = self.nav.send_goal_async(goal)

                    nav_goal = wait_for_result(
                        submission, goal_handle, accept_timeout, check
                    )

                    if not nav_goal.accepted:
                        raise RuntimeError("Retry rejected")
                    self.get_logger().info("Automatic reapproach accepted")

                    approach = wait_for_result(
                        nav_goal.get_result_async(),
                        goal_handle, action_timeout, check
                    )

                    submission = None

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
            result.message = str(error)
            self.get_logger().warning(str(error))
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
        finally:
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
