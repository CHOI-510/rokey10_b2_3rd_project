"""Opt-in, single-robot escape with a separately monitored command channel."""

import math
import time
from collections import deque
from copy import deepcopy

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import GetCostmap
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from repair_common.config_loader import load_timing

from .encounter_geometry import CostGrid, Rectangle, _sweep
from .terminal_alignment import yaw


ESCAPE_SPEED = .10
ESCAPE_DISTANCE = .45
DIRECTIONS = ((0., 1.), (0., -1.), (-1., 0.))


def require_protected_body(bounds):
    """Validate a measured stowed-body envelope before enabling recovery."""
    if (not bounds or len(bounds) != 4 or not all(map(math.isfinite, bounds))
            or not (-.52 <= bounds[0] < 0 < bounds[2] <= .52)
            or not (-.42 <= bounds[1] < 0 < bounds[3] <= .42)):
        raise ValueError(
            'Local escape requires verified bounds for the entire stowed robot '
            'within the protected footprint, including the arm and payload'
        )


class LocalEscape:
    def __init__(self, node, alignment, gate, nav, wait_result, authorize, callback_group, front_extension=0.0):
        self.node, self.alignment, self.gate = node, alignment, gate
        self.nav, self.wait_result, self.authorize = nav, wait_result, authorize
        self.front_extension = front_extension
        self.pending = None
        self.path_client = ActionClient(
            node, ComputePathToPose, 'compute_path_to_pose', callback_group=callback_group
        )
        self.scans = deque(maxlen=6)
        self.grid = self.monitor = None
        self.grid_request = None
        self.grid_requested_at = 0.
        self.publisher = node.create_publisher(Twist, 'cmd_vel_escape', 1)
        node.create_subscription(
            LaserScan, 'scan', self._scan, qos_profile_sensor_data, callback_group=callback_group)
        self.grid_client = node.create_client(
            GetCostmap, 'local_costmap/get_costmap', callback_group=callback_group)
        node.create_subscription(
            CollisionMonitorState, 'collision_monitor_state', self._monitor, 10, callback_group=callback_group)

    def _scan(self, message):
        self.scans.append((time.monotonic(), message))

    def _wall_age_s(self, base: float = 0.35) -> float:
        return max(base, float(load_timing().get('sensor_freshness_s', {}).get('wall_age_s', base)))

    def _clock_skew_s(self) -> float:
        return max(0.0, float(load_timing().get('sensor_freshness_s', {}).get('clock_skew_s', 0.0)))

    def _accept_s(self) -> float:
        return max(5.0, float(load_timing().get('move_to', {}).get('accept_s', 5.0)))

    def _update_grid(self):
        now = time.monotonic()
        wall_age = self._wall_age_s(0.35)
        request = self.grid_request
        if request is not None:
            if request.done():
                self.grid_request = None
                try:
                    response = request.result()
                except Exception as error:
                    self.grid = None
                    raise RuntimeError('Local costmap request failed') from error
                if response is not None and now - self.grid_requested_at <= wall_age:
                    self.grid = self.grid_requested_at, response.map
            elif now - self.grid_requested_at >= wall_age:
                self.grid_client.remove_pending_request(request)
                self.grid_request = self.grid = None
        if (self.grid_request is None and now - self.grid_requested_at >= .20
                and self.grid_client.service_is_ready()):
            self.grid_requested_at = now
            self.grid_request = self.grid_client.call_async(GetCostmap.Request())

    def _monitor(self, message):
        self.monitor = time.monotonic(), message

    def _require_monitor_connections(self):
        if (self.node.count_publishers('cmd_vel_monitored') != 1
                or self.node.count_publishers('collision_monitor_state') != 1
                or self.node.count_publishers('cmd_vel_escape_monitored') != 1
                or self.publisher.get_subscription_count() == 0):
            raise RuntimeError('Local escape requires both collision monitors and the normal Stop state')

    def _fresh(self, sample, age):
        if sample is None or time.monotonic() - sample[0] > self._wall_age_s(age):
            return False
        stamp = Time.from_msg(sample[1].header.stamp).nanoseconds
        return 0 < stamp and abs(self.node.get_clock().now().nanoseconds - stamp) <= (age + self._clock_skew_s()) * 1e9

    def _stopped(self):
        sample = self.alignment.odom
        sim_tol_ns = int((0.35 + self._clock_skew_s()) * 1e9)
        return bool(sample and time.monotonic() - sample[0] <= self._wall_age_s(0.35)
                    and abs(self.node.get_clock().now().nanoseconds - sample[1]) <= sim_tol_ns
                    and math.hypot(sample[2].linear.x, sample[2].linear.y) <= .03
                    and abs(sample[2].angular.z) <= .06)

    def _snapshot(self, after_scan_ns=0, after_grid_wall=0.):
        self._update_grid()
        grid = self.grid
        if not self._fresh(grid, .65):
            return None
        if grid[0] <= after_grid_wall:
            return None
        grid = grid[1]
        meta = grid.metadata
        if (grid.header.frame_id != 'odom' or meta.resolution <= 0
                or len(grid.data) != meta.size_x * meta.size_y or abs(yaw(meta.origin.orientation)) > 1e-6):
            return None
        buffer = self.alignment.buffer
        try:
            base = buffer.lookup_transform('odom', 'base_link', Time()).transform
        except TransformException:
            return None
        # A new scan can arrive one callback before the matching EKF TF.
        # Use only a recent scan that actually has a transform at its stamp.
        for entry in reversed(tuple(self.scans)):
            if not self._fresh(entry, .35):
                continue
            scan = entry[1]
            if Time.from_msg(scan.header.stamp).nanoseconds <= after_scan_ns:
                continue
            if not scan.ranges:
                return None
            try:
                laser = buffer.lookup_transform(
                    'odom', scan.header.frame_id, Time.from_msg(scan.header.stamp)).transform
            except TransformException:
                continue
            break
        else:
            return None
        # Raw lethal and unknown cells remain blocked. Inflated cells encode a
        # point-robot margin, so do not apply it again to the full swept body.
        cost = CostGrid(meta.origin.position.x, meta.origin.position.y, meta.resolution,
                        meta.size_x, meta.size_y, [int(value >= 254) for value in grid.data])
        angle = yaw(laser.rotation)
        points = []
        for i, value in enumerate(scan.ranges):
            if math.isnan(value) or value < scan.range_min:
                return None
            if math.isfinite(value) and value <= scan.range_max:
                direction = angle + scan.angle_min + i * scan.angle_increment
                points.append((laser.translation.x + value * math.cos(direction),
                               laser.translation.y + value * math.sin(direction)))
        if not points:
            return None
        return base.translation.x, base.translation.y, yaw(base.rotation), cost, points

    def _safe(self, sample, direction, distance):
        return self._clearance(sample, direction, distance) is not None

    def _clearance(self, sample, direction, distance):
        """Check the full straight sweep, including motion after braking begins."""
        if sample is None:
            return None
        x, y, angle, grid, points = sample
        dx, dy = direction
        # Preserve the normal Stop envelope on the advancing face. The
        # receding front face retains the body and the original rear margin.
        front = (.66 if not any(direction) else .56) + self.front_extension
        rear = .56 if dx == 0 else .66
        shift = (front - rear) / 2
        rect = Rectangle(x + shift * math.cos(angle), y + shift * math.sin(angle), angle,
                         (front + rear) / 2, .50)
        sweep, end = _sweep(rect, dx * (distance + .06), dy * (distance + .06))
        if not self.authorize(sweep) or not grid.clear(sweep):
            return None
        (fx, fy), (sx, sy) = sweep.axes

        def nearest(rectangle):
            return min(math.hypot(
                max(abs((px - rectangle.x) * fx + (py - rectangle.y) * fy) - rectangle.half_length, 0.),
                max(abs((px - rectangle.x) * sx + (py - rectangle.y) * sy) - rectangle.half_width, 0.),
            ) for px, py in points)

        swept_clearance = nearest(sweep)
        if swept_clearance <= 0.:
            return None
        return swept_clearance, nearest(end)


    def _blocked(self, after=0.):
        state = self.monitor
        return bool(
            state
            and state[0] > after
            and state[1].action_type == CollisionMonitorState.STOP
            and state[1].polygon_name == 'Stop'
        )

    def _stop_and_wait(self, parent, check):
        self.gate.hold_for_escape()
        self.publisher.publish(Twist())
        wait_s = max(4., float(load_timing().get('move_to', {}).get('wait_stop_s', 16.0)) * 0.5)
        until = time.monotonic() + wait_s
        stopped_since = None
        while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < until:
            check()
            if self._stopped():
                stamp = self.alignment.odom[1]
                if stopped_since is None:
                    stopped_since = stamp
                elif stamp - stopped_since >= 250_000_000:
                    return
            else:
                stopped_since = None
            time.sleep(.05)
        raise RuntimeError('Unable to confirm rest after local escape')

    def _escape(self, parent, check, deadline, attempted):
        command = Twist()
        self.gate.hold_for_escape()
        try:
            while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < deadline:
                check()
                sample = self._snapshot()
                if self._stopped() and sample is not None:
                    if self._safe(sample, (0., 0.), 0.):
                        return
                    candidates = [(score, direction) for direction in DIRECTIONS
                                  if direction not in attempted
                                  and (score := self._clearance(sample, direction, ESCAPE_DISTANCE)) is not None]
                    if candidates:
                        _, direction = max(candidates)
                        break
                time.sleep(.05)
            else:
                raise RuntimeError('No confirmed escape space before the MoveTo deadline')

            last_x, last_y = sample[:2]
            travelled = 0.
            dx, dy = direction
            command.linear.x, command.linear.y = dx * ESCAPE_SPEED, dy * ESCAPE_SPEED
            self.node.get_logger().info(f'Local escape started: {direction}')
            while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < deadline:
                check()
                sample = self._snapshot()
                if sample is None:
                    self.gate.hold_for_escape()
                    self.publisher.publish(Twist())
                    time.sleep(.05)
                    continue
                x, y, heading = sample[:3]

                travelled += math.hypot(
                    x - last_x, y - last_y
                )
                last_x, last_y = x, y

                # 현재 위치와 방향에서 정상 주행 공간 확인
                if self._safe(sample, (0., 0.), 0.):
                    self.node.get_logger().info(
                        f'Local escape: safe space secured, '
                        f'travelled={travelled:.3f} m'
                    )
                    return

                # 기존 45cm는 한 번의 회피 이동 상한으로만 사용
                # 정확히 45cm 이동하는 것을 요구하지 않음
                remaining = ESCAPE_DISTANCE - travelled

                if remaining <= 0:
                    self.node.get_logger().info(
                        f'Local escape: segment ended, '
                        f'travelled={travelled:.3f} m; rescan required'
                    )
                    return

                # 이후 기존 실시간 장애물 및 이동 공간 검사 유지
                if not self._safe(sample, direction, remaining):
                    self.node.get_logger().warning(f'Local escape corridor no longer confirmed clear: {direction}')
                    return direction
                self._require_monitor_connections()
                self.gate.allow_escape_command(command)
                self.publisher.publish(command)
                time.sleep(.05)
            raise RuntimeError('Local escape canceled or timed out')
        finally:
            self.gate.hold_for_escape()
            self.publisher.publish(Twist())


    def _fresh_surroundings(self, parent, check, deadline):
        wall = time.monotonic()
        stamp = self.node.get_clock().now().nanoseconds
        until = min(deadline, wall + max(5., self._wall_age_s(0.35) * 7.5))

        self.node.get_logger().info('RESCAN: started')

        while (
            rclpy.ok()
            and not parent.is_cancel_requested
            and time.monotonic() < until
        ):
            check()

            sample = self._snapshot(
                after_scan_ns=stamp,
                after_grid_wall=wall,
            )

            if sample is not None and self._stopped():
                self.node.get_logger().info(
                    f'RESCAN: completed, '
                    f'obstacle_points={len(sample[4])}'
                )
                return sample

            time.sleep(.05)

        raise RuntimeError('RESCAN: fresh data unavailable')

    def _path_available(self, parent, goal, check, deadline):
        if not self.path_client.server_is_ready():
            raise RuntimeError('Existing Nav2 Planner unavailable')

        remaining = deadline - time.monotonic()
        if remaining <= 0.:
            return None

        request = ComputePathToPose.Goal()
        request.goal = deepcopy(goal.pose)
        request.goal.header.stamp = (
            self.node.get_clock().now().to_msg()
        )
        request.planner_id = 'GridBased'
        request.use_start = False

        submission = self.path_client.send_goal_async(request)
        handle = self.wait_result(
            submission, parent, min(self._accept_s(), remaining), check
        )

        if not handle.accepted:
            return None

        future = handle.get_result_async()

        try:
            remaining = deadline - time.monotonic()
            if remaining <= 0.:
                return None

            response = self.wait_result(
                future, parent, min(self._accept_s(), remaining), check
            )

            valid = (
                response.status == GoalStatus.STATUS_SUCCEEDED
                and response.result.error_code == 0
                and bool(response.result.path.poses)
            )

            self.node.get_logger().info(
                f'RESCAN: planner_path_available={valid}'
            )
            return response.result.path if valid else None

        finally:
            if not future.done():
                handle.cancel_goal_async()


    def _path_prefix_clear(self, sample, path):
        """Check the first metre of the planned path
        against the existing normal Stop envelope.
        """
        if sample is None or not path.poses:
            return False

        x, y, angle, grid, points = sample
        frame = path.header.frame_id

        if not frame:
            return False

        try:
            transform = self.alignment.buffer.lookup_transform(
                'odom', frame, Time()
            ).transform
        except TransformException:
            return False

        theta = yaw(transform.rotation)
        c, s = math.cos(theta), math.sin(theta)

        fx, fy = math.cos(angle), math.sin(angle)

        def clear_at(px, py):
            # 기존 Stop 영역 유지
            # 전방 0.66m / 후방 0.56m / 좌우 0.50m
            offset = .05 + self.front_extension / 2
            half_length = .61 + self.front_extension / 2
            cx = px + offset * fx
            cy = py + offset * fy

            rect = Rectangle(
                cx, cy, angle, half_length, .50
            )

            if not grid.clear(rect):
                return False

            for ox, oy in points:
                dx, dy = ox - cx, oy - cy
                forward = dx * fx + dy * fy
                lateral = -dx * fy + dy * fx

                if abs(forward) <= half_length and abs(lateral) <= .50:
                    return False

            return True

        previous = (x, y)
        checked = 0.
        horizon = 1.0

        if not clear_at(x, y):
            return False

        for index, pose in enumerate(path.poses):
            if pose.header.frame_id not in ('', frame):
                return False

            p = pose.pose.position

            target = (
                transform.translation.x + c*p.x - s*p.y,
                transform.translation.y + s*p.x + c*p.y,
            )

            if not all(math.isfinite(v) for v in target):
                return False

            dx = target[0] - previous[0]
            dy = target[1] - previous[1]
            distance = math.hypot(dx, dy)

            # 현재 위치와 경로 시작점 불일치 방지
            if index == 0 and distance > .20:
                self.node.get_logger().warning(
                    'RESCAN: path start mismatch'
                )
                return False

            if distance < 1e-6:
                continue

            length = min(distance, horizon - checked)
            steps = max(1, math.ceil(length / .025))

            for i in range(1, steps + 1):
                ratio = (length * i / steps) / distance

                px = previous[0] + dx * ratio
                py = previous[1] + dy * ratio

                if not clear_at(px, py):
                    self.node.get_logger().warning(
                        'RESCAN: unsafe path prefix'
                    )
                    return False

            checked += length
            previous = target

            if checked >= horizon:
                break

        self.node.get_logger().info(
            f'RESCAN: path_prefix_clear=True, '
            f'checked_distance={checked:.3f}m'
        )

        return True

    def _resume(self, parent, check, deadline, goal):
        attempted = set()

        # 기존 주행 명령 차단 상태에서 시작
        self._stop_and_wait(parent, check)

        while (
            rclpy.ok()
            and not parent.is_cancel_requested
            and time.monotonic() < deadline
        ):
            check()

            # 정지 직후 또는 회피 직후 재탐색
            sample = self._fresh_surroundings(
                parent, check, deadline
            )

            normal_clear = self._safe(
                sample, (0., 0.), 0.
            )

            if normal_clear:
                # 기존 목적지로 이동 가능한 경로가 있는지 확인
                path = self._path_available(
                    parent, goal, check, deadline
                )

                if path is not None:
                    sample = self._fresh_surroundings(
                        parent, check, deadline
                    )

                    if (
                        self._safe(sample, (0., 0.), 0.)
                        and self._path_prefix_clear(sample, path)
                    ):
                        cutoff = time.monotonic()

                        self.node.get_logger().info(
                            'RESCAN: resume original destination'
                        )
                        return cutoff

                # 경로가 없으면 무리하게 출발하지 않음
                time.sleep(.20)
                continue

            # 안전 영역이 막힌 경우에만 기존 회피 기능 실행
            rejected = self._escape(
                parent, check, deadline, attempted
            )

            self._stop_and_wait(parent, check)

            if rejected is not None:
                attempted.add(rejected)

            # 반복문으로 돌아가 주변 재탐색

        raise RuntimeError(
            'RESCAN: no safe route before recovery deadline'
        )

    def approach(self, parent, goal, check):
        self._require_monitor_connections()
        deadline = time.monotonic() + float(load_timing()['move_to']['action_s'])
        resumed_after = 0.
        while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < deadline:
            self.pending = self.nav.send_goal_async(goal)
            handle = self.wait_result(self.pending, parent, 5., check)
            if not handle.accepted:
                self.pending = None
                raise RuntimeError('Nav2 rejected local escape approach')
            result = handle.get_result_async()
            held_on_completion = bool(resumed_after and result.done())
            if resumed_after and not held_on_completion:
                check()
                if parent.is_cancel_requested or time.monotonic() >= deadline:
                    raise RuntimeError('Local escape approach canceled or timed out')
                self._require_monitor_connections()
                self.gate.finish_escape()
            while not result.done() and not self._blocked(resumed_after):
                check()
                self._require_monitor_connections()
                if parent.is_cancel_requested or time.monotonic() >= deadline:
                    raise RuntimeError('Local escape approach canceled or timed out')
                time.sleep(.02)
            if result.done():
                self.pending = None
                check()
                if parent.is_cancel_requested:
                    raise RuntimeError('Local escape approach canceled')
                if result.result().status == GoalStatus.STATUS_SUCCEEDED:
                    if held_on_completion:
                        self.gate.finish_escape()
                    return
                raise RuntimeError('Nav2 approach failed before local escape')
            self.gate.hold_for_escape()
            handle.cancel_goal_async()
            end = self.wait_result(result, parent, 10., check)
            if end.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
                                  GoalStatus.STATUS_SUCCEEDED):
                raise RuntimeError('Nav2 cancellation not confirmed')
            self.pending = None
            resumed_after = self._resume(
                parent, check,
                min(deadline, time.monotonic() + 30.),
                goal
            )
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        raise RuntimeError('Local escape approach deadline expired')

    def approach_through(self, parent, client, route, check):
        """Resume a charging route with all waypoints not observed as passed."""
        self._require_monitor_connections()
        deadline = time.monotonic() + float(load_timing()['move_to']['action_s'])
        resumed_after = 0.
        while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < deadline:
            self.pending = client.send_goal_async(route.goal(), feedback_callback=route.feedback)
            handle = self.wait_result(self.pending, parent, 5., check)
            if not handle.accepted:
                self.pending = None
                raise RuntimeError('Nav2 rejected charging route')
            result = handle.get_result_async()
            held_on_completion = bool(resumed_after and result.done())
            if resumed_after and not held_on_completion:
                check()
                if parent.is_cancel_requested or time.monotonic() >= deadline:
                    raise RuntimeError('Charging route canceled or timed out')
                self._require_monitor_connections()
                self.gate.finish_escape()
            while not result.done() and not self._blocked(resumed_after):
                check()
                self._require_monitor_connections()
                if parent.is_cancel_requested or time.monotonic() >= deadline:
                    raise RuntimeError('Charging route canceled or timed out')
                time.sleep(.02)
            if result.done():
                self.pending = None
                check()
                if parent.is_cancel_requested:
                    raise RuntimeError('Charging route canceled')
                if result.result().status != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError('Charging route failed before local escape')
                if not route.passed():
                    raise RuntimeError('Charging waypoint passage was not observed')
                if held_on_completion:
                    self.gate.finish_escape()
                return
            self.gate.hold_for_escape()
            handle.cancel_goal_async()
            end = self.wait_result(result, parent, 10., check)
            if end.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
                                  GoalStatus.STATUS_SUCCEEDED):
                raise RuntimeError('Charging route cancellation not confirmed')
            self.pending = None
            next_goal = NavigateToPose.Goal()
            next_goal.pose = route.next_pose()
            resumed_after = self._resume(parent, check, min(deadline, time.monotonic() + 30.), next_goal)
        raise RuntimeError('Charging route deadline expired')
