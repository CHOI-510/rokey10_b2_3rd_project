"""Keep the outer MoveTo action alive while Nav2 yields and resumes."""

import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from rclpy.action import ActionClient
from std_msgs.msg import String

from repair_common.config_loader import load_timing


LEASE_SEC = 1.0


class _YieldToEncounter(Exception):
    pass


class EncounterMove:
    def __init__(self, node, nav, group, wait_result, *, local_escape=None, gate=None):
        self.node, self.nav, self.wait_result = node, nav, wait_result
        self.local_escape = local_escape
        self.gate = gate if gate is not None else (local_escape.gate if local_escape is not None else None)
        self.follow = ActionClient(node, FollowPath, 'follow_path', callback_group=group)
        self.pub = node.create_publisher(String, 'encounter/status', 10)
        node.create_subscription(String, 'encounter/command', self._receive, 10, callback_group=group)
        self.command = None
        self.pending = None

    def _receive(self, message):
        try:
            data = json.loads(message.data)
            if not isinstance(data.get('goal'), str) or not isinstance(data.get('session'), str):
                return
            if data.get('mode') not in ('hold', 'yield', 'pass', 'resume', 'abort'):
                return
            self.command = (time.monotonic(), data)
        except (AttributeError, ValueError):
            return

    def _status(self, goal_id, session, phase):
        self.pub.publish(String(data=json.dumps({
            'goal': goal_id, 'session': session, 'phase': phase,
        })))

    def _accept_s(self) -> float:
        return max(5.0, float(load_timing().get('move_to', {}).get('accept_s', 5.0)))

    def _start(self, client, goal, parent, feedback_callback=None):
        if not client.server_is_ready():
            raise RuntimeError('Encounter Nav2 action server is unavailable')
        if client is self.nav:
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        self.pending = (client.send_goal_async(goal, feedback_callback=feedback_callback)
                        if feedback_callback is not None else client.send_goal_async(goal))
        handle = self.wait_result(self.pending, parent, self._accept_s())
        if not handle.accepted:
            self.pending = None
            raise RuntimeError('Nav2 rejected the encounter movement')
        return handle, handle.get_result_async()

    def _halt(self, active, parent, goal_id: str = '', session: str = '', phase: str = ''):
        if self.gate is not None:
            self.gate.hold_motion()
        if active is None:
            self.pending = None
            return
        handle, result = active
        try:
            if goal_id:
                self._status(goal_id, session, phase)
            if not result.done():
                cancel_s = max(2.0, self._accept_s() * 0.5)
                self.wait_result(handle.cancel_goal_async(), parent, cancel_s)
                if goal_id:
                    self._status(goal_id, session, phase)
                self.wait_result(result, parent, max(3.0, cancel_s))
        finally:
            if self.gate is not None:
                self.gate.hold_motion()
            self.pending = None

    def _lateral_path(self, data):
        start, target = tuple(data['start']), tuple(data['target'])
        if len(start) != 2 or len(target) != 3 or not all(map(math.isfinite, (*start, *target))):
            raise RuntimeError('Invalid encounter path')
        yaw = target[2]
        dx, dy = target[0] - start[0], target[1] - start[1]
        if abs(dx * math.cos(yaw) + dy * math.sin(yaw)) > .01:
            raise RuntimeError('Encounter path is not lateral')
        goal = FollowPath.Goal()
        goal.controller_id = 'FollowPathLateral'
        goal.path.header.frame_id = 'map'
        goal.path.header.stamp = self.node.get_clock().now().to_msg()
        samples = max(2, math.ceil(math.hypot(dx, dy) / .05))
        for i in range(samples + 1):
            pose = PoseStamped(header=goal.path.header)
            pose.pose.position.x = start[0] + i / samples * dx
            pose.pose.position.y = start[1] + i / samples * dy
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            goal.path.poses.append(pose)
        return goal

    def _fresh_command(self, goal_id: str, retired: set, now: float | None = None) -> dict:
        if now is None:
            now = time.monotonic()
        lease_sec = max(
            LEASE_SEC,
            float(load_timing().get('sensor_freshness_s', {}).get('wall_age_s', 0.35)) * 2.5,
        )
        message = self.command
        data = message[1] if message and now - message[0] < lease_sec else {}
        if data.get('goal') != goal_id or data.get('session') in retired:
            return {}
        return data

    def approach(self, parent, original, route=None, through_client=None, check=lambda: None):
        goal_id = bytes(parent.goal_id.uuid).hex()
        session = ''
        retired = set()
        deadline = time.monotonic() + float(load_timing()['move_to']['action_s'])
        phase = 'moving'
        original_done = False
        active = None
        published = 0.
        resumed_after = 0.
        if self.local_escape is not None:
            self.local_escape._require_monitor_connections()

        def start_original():
            if route is not None:
                return self._start(through_client, route.goal(), parent, route.feedback)
            original.pose.header.stamp = self.node.get_clock().now().to_msg()
            return self._start(self.nav, original, parent)

        try:
            active = start_original()
            held_on_completion = False
            while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < deadline:
                check()
                now = time.monotonic()
                data = self._fresh_command(goal_id, retired, now)
                if session and data.get('session') != session:
                    raise RuntimeError('Encounter command lease lost')
                if data.get('mode') == 'abort':
                    raise RuntimeError('No safe encounter maneuver')
                if data.get('mode') == 'hold' and not session:
                    session = data['session']
                    self._halt(active, parent, goal_id, session, phase)
                    active, phase = None, 'holding'
                if session:
                    mode = data['mode']
                    if mode == 'yield' and phase == 'holding':
                        active = self._start(self.follow, self._lateral_path(data), parent)
                        phase = 'yielding'
                    if mode == 'pass' and phase == 'holding':
                        active = start_original()
                        phase = 'passing'
                    if mode == 'resume':
                        if phase == 'parked':
                            active = start_original()
                        elif phase not in ('passing', 'arrived'):
                            raise RuntimeError('Unexpected encounter release')
                        self._status(goal_id, session, 'released')
                        retired.add(session)
                        session, phase = '', 'moving'
                        if original_done:
                            return
                elif (phase == 'moving' and self.local_escape is not None
                        and not active[1].done() and self.local_escape._blocked(resumed_after)):
                    # Give Layer 2 encounter_coordinator priority before triggering single-robot local escape.
                    grace = now + 0.25
                    while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < grace:
                        check()
                        data = self._fresh_command(goal_id, retired)
                        if data.get('mode') == 'hold':
                            break
                        time.sleep(0.02)
                    if data.get('mode') == 'hold':
                        session = data['session']
                        self._halt(active, parent, goal_id, session, phase)
                        active, phase = None, 'holding'
                        continue
                    self.local_escape.gate.hold_for_escape()
                    self._halt(active, parent)
                    active = None
                    escape_goal = original
                    if route is not None:
                        escape_goal = NavigateToPose.Goal()
                        escape_goal.pose = route.next_pose()

                    def escape_check():
                        check()
                        if self._fresh_command(goal_id, retired).get('mode') in ('hold', 'abort'):
                            raise _YieldToEncounter()

                    try:
                        esc_window = max(30.0, float(load_timing().get('move_to', {}).get('wait_stop_s', 16.0)) * 1.8)
                        resumed_after = self.local_escape._resume(
                            parent, escape_check, min(deadline, time.monotonic() + esc_window), escape_goal)
                    except _YieldToEncounter:
                        self.local_escape.gate.finish_escape()
                        continue
                    active = start_original()
                    if active[1].done():
                        held_on_completion = True
                    else:
                        self.local_escape.gate.finish_escape()
                if active is not None and active[1].done():
                    result = self.wait_result(active[1], parent, 0.2)
                    active, self.pending = None, None
                    if self.gate is not None:
                        self.gate.hold_motion()
                    if result.status != GoalStatus.STATUS_SUCCEEDED:
                        raise RuntimeError(f'Nav2 returned status {result.status} during {phase}')
                    if phase == 'yielding':
                        phase = 'parked'
                    elif phase == 'passing':
                        if route is not None and not route.passed():
                            raise RuntimeError('Charging waypoint passage was not observed')
                        original_done, phase = True, 'arrived'
                    else:
                        if held_on_completion and self.local_escape is not None:
                            self.local_escape.gate.finish_escape()
                        if route is not None and not route.passed():
                            raise RuntimeError('Charging waypoint passage was not observed')
                        return
                if now - published >= .1:
                    self._status(goal_id, session, phase)
                    published = now
                time.sleep(.02)
            raise RuntimeError('MoveTo canceled or encounter deadline exceeded')
        finally:
            self._status(goal_id, session, 'inactive')
