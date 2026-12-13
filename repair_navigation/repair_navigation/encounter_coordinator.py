"""Single coordinator for a two-robot MoveTo encounter."""

import json
import math
import time
from uuid import uuid4

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from .encounter_geometry import (
    CostGrid, Footprint, Rectangle, RobotPose, choose_lateral_yield, predicted_encounter,
)
from .terminal_alignment import yaw


MARGIN = .10


class LocalGrids:
    """Evaluate a map-frame sweep against the observed local costmaps."""

    def __init__(self, grids):
        self.grids = grids
        self.resolution = min(grid.resolution for grid, _ in grids)

    def clear(self, rect):
        covered = False
        for grid, transform in self.grids:
            r = yaw(transform.rotation)
            c, s = math.cos(r), math.sin(r)
            local = Rectangle(transform.translation.x + c * rect.x - s * rect.y,
                              transform.translation.y + s * rect.x + c * rect.y,
                              rect.yaw + r, rect.half_length, rect.half_width)
            dx, dy = local.extent((1, 0)), local.extent((0, 1))
            xmin, ymin = grid.origin_x, grid.origin_y
            xmax = xmin + grid.width * grid.resolution
            ymax = ymin + grid.height * grid.resolution
            if local.x+dx < xmin or local.x-dx > xmax or local.y+dy < ymin or local.y-dy > ymax:
                continue
            if not grid.clear(local):
                return False
            covered = True
        return covered


class Robot:
    def __init__(self, node, name, footprint):
        self.node, self.name, self.footprint = node, name, footprint
        self.tf = Buffer()
        self.data = {}
        self.monitor_ok = 0.
        self.checks = None
        prefix = f'/{name}'
        self.publisher = node.create_publisher(String, prefix + '/encounter/command', 10)
        node.create_subscription(String, prefix + '/encounter/status', self.status, 10)
        node.create_subscription(TFMessage, prefix + '/tf',
                                 lambda msg: self.update_tf(msg, False), qos_profile_sensor_data)
        node.create_subscription(TFMessage, prefix + '/tf_static',
                                 lambda msg: self.update_tf(msg, True),
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for key, topic, kind, qos in (
            ('scan', 'scan', LaserScan, qos_profile_sensor_data),
            ('odom', 'odometry/filtered', Odometry, qos_profile_sensor_data),
            ('grid', 'local_costmap/costmap_raw', Costmap, QoSProfile(depth=5)),
        ):
            node.create_subscription(kind, prefix + '/' + topic,
                                     lambda msg, k=key: self.store(k, msg), qos)
        self.parameters = node.create_client(GetParameters, prefix + '/collision_monitor/get_parameters')
        self.lifecycle = node.create_client(GetState, prefix + '/collision_monitor/get_state')

    def store(self, key, value):
        self.data[key] = (time.monotonic(), value)

    def status(self, msg):
        try:
            data = json.loads(msg.data)
            if all(isinstance(data.get(key), str) for key in ('goal', 'session', 'phase')):
                self.store('status', data)
        except (AttributeError, ValueError):
            pass

    def update_tf(self, msg, static):
        setter = self.tf.set_transform_static if static else self.tf.set_transform
        for transform in msg.transforms:
            setter(transform, self.name)

    def check_monitor(self, now):
        if self.checks:
            started, params, state = self.checks
            if params.done() and state.done():
                self.checks = None
                try:
                    values = params.result().values
                    active = state.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                    self.monitor_ok = now if (
                        active and len(values) == 3 and values[0].bool_value
                        and values[1].bool_value and values[2].double_value > 0
                    ) else 0.
                except (AttributeError, RuntimeError):
                    self.monitor_ok = 0.
            elif now - started > 1.:
                params.cancel()
                state.cancel()
                self.checks = None
                self.monitor_ok = 0.
        if not self.checks and self.parameters.service_is_ready() and self.lifecycle.service_is_ready():
            request = GetParameters.Request(names=['Stop.enabled', 'scan.enabled', 'source_timeout'])
            self.checks = (now, self.parameters.call_async(request), self.lifecycle.call_async(GetState.Request()))
        return now - self.monitor_ok < 1.

    def sample(self, now):
        if not self.check_monitor(now):
            return None
        for key, age in (('status', .5), ('scan', .35), ('odom', .35), ('grid', 1.5)):
            if key not in self.data or now - self.data[key][0] > age:
                return None
        scan, odom, cost = (self.data[key][1] for key in ('scan', 'odom', 'grid'))
        current = self.node.get_clock().now().nanoseconds
        for message, age in ((scan, .35), (odom, .35), (cost, 1.5)):
            if abs(current - Time.from_msg(message.header.stamp).nanoseconds) > age * 1e9:
                return None
        meta = cost.metadata
        if (not scan.ranges or meta.resolution <= 0 or len(cost.data) != meta.size_x * meta.size_y
                or abs(yaw(meta.origin.orientation)) > 1e-6):
            return None
        try:
            if not self.tf.can_transform('base_link', scan.header.frame_id, Time.from_msg(scan.header.stamp)):
                return None
            resolved = self.tf.lookup_transform('map', 'base_link', Time())
            transform = self.tf.lookup_transform(cost.header.frame_id, 'map', Time.from_msg(cost.header.stamp))
        except TransformException:
            return None
        if abs(current - Time.from_msg(resolved.header.stamp).nanoseconds) > 350_000_000:
            return None
        pose = resolved.transform
        angle = yaw(pose.rotation)
        c, s = math.cos(angle), math.sin(angle)
        twist = odom.twist.twist
        vx, vy = twist.linear.x, twist.linear.y
        state = RobotPose(self.name, pose.translation.x, pose.translation.y, angle, self.footprint)
        grid = CostGrid(meta.origin.position.x, meta.origin.position.y, meta.resolution,
                        meta.size_x, meta.size_y, cost.data)
        return state, (c*vx-s*vy, s*vx+c*vy), twist.angular.z, (grid, transform.transform)

    def command(self, session, goal, mode, **extra):
        self.publisher.publish(String(data=json.dumps(dict(session=session, goal=goal, mode=mode, **extra))))


def stopped(sample):
    return math.hypot(*sample[1]) <= .025 and abs(sample[2]) <= .05


def passed(parked, peer, approach_yaw):
    axis = (math.cos(approach_yaw), math.sin(approach_yaw))
    separation = (peer.x-parked.x)*axis[0] + (peer.y-parked.y)*axis[1]
    extent = sum(Rectangle(0, 0, p.yaw, p.footprint.half_length+MARGIN,
                           p.footprint.half_width+MARGIN).extent(axis) for p in (parked, peer))
    return separation > extent


class EncounterCoordinator(Node):
    def __init__(self):
        super().__init__('encounter_coordinator')
        names = self.declare_parameter('robots', ['']).value
        length = self.declare_parameter('half_length', 0.).value
        width = self.declare_parameter('half_width', 0.).value
        verified = self.declare_parameter('safety_verified', False).value
        if not verified or len(set(names)) != 2 or len(names) != 2 or not all(names) or min(length, width) <= 0:
            raise ValueError('Two robots, a Nav2 footprint and verified collision protection are required')
        self.robots = {name: Robot(self, name, Footprint(length, width)) for name in names}
        self.attempted = set()
        self.session = None
        self.create_timer(.1, self.tick)

    def send(self, modes, path_for=None):
        ctx = self.session
        for name, mode in modes.items():
            extra = ctx['path'] if name == path_for else {}
            self.robots[name].command(ctx['id'], ctx['goals'][name], mode, **extra)

    def tick(self):
        now = time.monotonic()
        status = {name: robot.data.get('status', (0., {}))[1] for name, robot in self.robots.items()}
        samples = {name: robot.sample(now) for name, robot in self.robots.items()}
        ctx = self.session
        if ctx is None:
            self.attempted.intersection_update(s.get('goal') for s in status.values())
            if (not all(samples.values()) or any(s.get('phase') != 'moving' or s.get('session')
                    or s.get('goal') in self.attempted for s in status.values())):
                return
            first, second = samples.values()
            if not predicted_encounter(first[0], second[0], first[1], second[1], horizon=2.5, margin=MARGIN):
                return
            goals = {name: s['goal'] for name, s in status.items()}
            self.attempted.update(goals.values())
            self.session = dict(id=uuid4().hex, goals=goals, phase='hold', deadline=now+8.)
            self.send(dict.fromkeys(self.robots, 'hold'))
            return
        phase = ctx['phase']
        if phase == 'abort':
            self.send(dict.fromkeys(self.robots, 'abort'))
            if now > ctx['deadline']:
                self.session = None
            return
        if phase == 'resume':
            pending = [name for name, s in status.items() if s.get('goal') == ctx['goals'][name]
                       and s.get('session') == ctx['id'] and s.get('phase') not in ('released', 'inactive')]
            if not pending:
                self.session = None
            elif now > ctx['deadline'] or not all(samples.values()):
                self.abort(now, 'Release was not acknowledged or safety input is stale')
            else:
                self.send(dict.fromkeys(pending, 'resume'))
            return
        if (now > ctx['deadline'] or not all(samples.values())
                or any(s.get('goal') != ctx['goals'][name] or s.get('phase') == 'inactive'
                       for name, s in status.items())):
            self.abort(now, 'Encounter timed out or lost a robot or safety input')
            return
        acknowledged = all(s.get('session') == ctx['id'] for s in status.values())
        if phase == 'hold':
            self.send(dict.fromkeys(self.robots, 'hold'))
            if not acknowledged or any(s['phase'] != 'holding' for s in status.values()):
                return
            if not all(map(stopped, samples.values())):
                return
            first, second = samples.values()
            choice = choose_lateral_yield(first[0], second[0], LocalGrids([first[3], second[3]]),
                                          margin=MARGIN, max_shift=1.6)
            if choice is None:
                self.abort(now, 'No lateral corridor is confirmed clear')
                return
            mover, peer = choice.robot_id, choice.waiting_robot_id
            start = samples[mover][0]
            ctx.update(phase='yield', deadline=now+18., mover=mover, peer=peer,
                       path={'start': (start.x, start.y), 'target': (choice.x, choice.y, choice.yaw)},
                       approach_yaw=samples[peer][0].yaw)
        elif phase == 'yield':
            mover, peer = ctx['mover'], ctx['peer']
            self.send({mover: 'yield', peer: 'hold'}, path_for=mover)
            target = ctx['path']['target']
            pose = samples[mover][0]
            error = abs(math.remainder(pose.yaw-target[2], 2.*math.pi))
            if (acknowledged and status[mover]['phase'] == 'parked' and stopped(samples[mover])
                    and status[peer]['phase'] == 'holding' and stopped(samples[peer])
                    and math.hypot(pose.x-target[0], pose.y-target[1]) <= .04 and error <= .05):
                ctx.update(phase='pass', deadline=now+25.)
        elif phase == 'pass':
            mover, peer = ctx['mover'], ctx['peer']
            if not stopped(samples[mover]):
                self.abort(now, 'Parked robot moved during pass')
                return
            if (acknowledged and status[peer]['phase'] in ('passing', 'arrived')
                    and passed(samples[mover][0], samples[peer][0], ctx['approach_yaw'])):
                ctx.update(phase='resume', deadline=now+3.)
                self.send(dict.fromkeys(self.robots, 'resume'))
            else:
                self.send({mover: 'yield', peer: 'pass'}, path_for=mover)

    def abort(self, now, reason):
        self.get_logger().warning(reason)
        self.session.update(phase='abort', deadline=now+2.)
        self.send(dict.fromkeys(self.robots, 'abort'))


def main():
    rclpy.init()
    node = EncounterCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
