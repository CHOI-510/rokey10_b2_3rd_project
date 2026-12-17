"""Keep the outer MoveTo action alive while Nav2 yields and resumes."""

import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from std_msgs.msg import String


LEASE_SEC = 1.0


class EncounterMove:
    def __init__(self, node, nav, group, wait_result):
        self.node, self.nav, self.wait_result = node, nav, wait_result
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

    def _start(self, client, goal, parent, feedback_callback=None):
        if not client.server_is_ready():
            raise RuntimeError('Encounter Nav2 action server is unavailable')
        if client is self.nav:
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        self.pending = (client.send_goal_async(goal, feedback_callback=feedback_callback)
                        if feedback_callback is not None else client.send_goal_async(goal))
        handle = self.wait_result(self.pending, parent, 5.0)
        if not handle.accepted:
            self.pending = None
            raise RuntimeError('Nav2 rejected the encounter movement')
        return handle, handle.get_result_async()

    def _halt(self, active, parent):
        if active is None:
            return
        handle, result = active
        if not result.done():
            self.wait_result(handle.cancel_goal_async(), parent, 2.0)
            self.wait_result(result, parent, 3.0)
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

    def approach(self, parent, original, route=None, through_client=None):
        goal_id = bytes(parent.goal_id.uuid).hex()
        session = ''
        retired = set()
        deadline = time.monotonic() + 240.
        phase = 'moving'
        original_done = False
        active = None
        published = 0.

        def start_original():
            if route is not None:
                return self._start(through_client, route.goal(), parent, route.feedback)
            return self._start(self.nav, original, parent)

        try:
            active = start_original()
            while rclpy.ok() and not parent.is_cancel_requested and time.monotonic() < deadline:
                now = time.monotonic()
                message = self.command
                data = message[1] if message and now - message[0] < LEASE_SEC else {}
                if data.get('goal') != goal_id or data.get('session') in retired:
                    data = {}
                if session and data.get('session') != session:
                    raise RuntimeError('Encounter command lease lost')
                if data.get('mode') == 'abort':
                    raise RuntimeError('No safe encounter maneuver')
                if data.get('mode') == 'hold' and not session:
                    session = data['session']
                    self._halt(active, parent)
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
                if active is not None and active[1].done():
                    result = self.wait_result(active[1], parent, 0.2)
                    active, self.pending = None, None
                    if result.status != GoalStatus.STATUS_SUCCEEDED:
                        raise RuntimeError(f'Nav2 returned status {result.status} during {phase}')
                    if phase == 'yielding':
                        phase = 'parked'
                    elif phase == 'passing':
                        if route is not None and not route.passed():
                            raise RuntimeError('Charging waypoint passage was not observed')
                        original_done, phase = True, 'arrived'
                    else:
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
