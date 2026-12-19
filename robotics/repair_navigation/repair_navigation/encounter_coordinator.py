"""Coordinator for pairwise MoveTo encounters across 2 or more active robots."""

from itertools import combinations
import json
import math
from pathlib import Path
import time
from uuid import uuid4

import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from repair_common.config_loader import ConfigLoader, load_timing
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
        self.last_fail_reason = ''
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
        monitor_timeout = max(2.0, float(load_timing().get('sensor_freshness_s', {}).get('wall_age_s', 0.35)) * 1.5)
        if self.checks:
            started, params, state = self.checks
            if params.done() and state.done():
                self.checks = None
                try:
                    values = params.result().values
                    active = state.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                    if (active and len(values) == 3 and values[0].bool_value
                            and values[1].bool_value and values[2].double_value > 0):
                        self.monitor_ok = now
                    else:
                        self.monitor_ok = 0.
                except (AttributeError, RuntimeError):
                    self.monitor_ok = 0.
            elif now - started > monitor_timeout:
                params.cancel()
                state.cancel()
                self.checks = None
        if not self.checks and self.parameters.service_is_ready() and self.lifecycle.service_is_ready():
            request = GetParameters.Request(names=['Stop.enabled', 'scan.enabled', 'source_timeout'])
            self.checks = (now, self.parameters.call_async(request), self.lifecycle.call_async(GetState.Request()))
        return now - self.monitor_ok < monitor_timeout

    def sample(self, now):
        if not self.check_monitor(now):
            self.last_fail_reason = 'monitor'
            return None
        wall_age = float(load_timing().get('sensor_freshness_s', {}).get('wall_age_s', 0.35))
        for key, age in (('status', max(0.5, wall_age * 3.0)), ('scan', max(0.35, wall_age)),
                         ('odom', max(0.35, wall_age)), ('grid', max(1.5, wall_age * 2.5))):
            if key not in self.data or now - self.data[key][0] > age:
                delta = round(now - self.data[key][0], 3) if key in self.data else 'missing'
                self.last_fail_reason = f'{key}_wall({delta}>{age})'
                return None
        scan, odom, cost = (self.data[key][1] for key in ('scan', 'odom', 'grid'))
        current = self.node.get_clock().now().nanoseconds
        for label, message, age in (('scan', scan, .35), ('odom', odom, .35), ('grid', cost, 1.5)):
            lag = abs(current - Time.from_msg(message.header.stamp).nanoseconds) / 1e9
            if lag > age:
                self.last_fail_reason = f'{label}_sim({lag:.3f}>{age})'
                return None
        meta = cost.metadata
        if (not scan.ranges or meta.resolution <= 0 or len(cost.data) != meta.size_x * meta.size_y
                or abs(yaw(meta.origin.orientation)) > 1e-6):
            self.last_fail_reason = 'grid_meta'
            return None
        try:
            if not self.tf.can_transform('base_link', scan.header.frame_id, Time.from_msg(scan.header.stamp)):
                self.last_fail_reason = 'tf_scan'
                return None
            resolved = self.tf.lookup_transform('map', 'base_link', Time())
            transform = self.tf.lookup_transform(cost.header.frame_id, 'map', Time.from_msg(cost.header.stamp))
        except TransformException:
            self.last_fail_reason = 'tf_lookup'
            return None
        tf_lag = abs(current - Time.from_msg(resolved.header.stamp).nanoseconds) / 1e9
        if tf_lag > 0.35:
            self.last_fail_reason = f'tf_sim({tf_lag:.3f}>0.35)'
            return None
        self.last_fail_reason = ''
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


def _load_default_footprints(names, half_length: float, half_width: float) -> dict[str, Footprint]:
    """Resolve per-robot footprints (robot3 extended suction footprint vs default)."""
    footprints = {}
    base_hl, base_hw = half_length, half_width
    if min(base_hl, base_hw) <= 0:
        safety = ConfigLoader().load('safety/navigation.yaml')['footprint_m']
        base_hl = max(abs(x) for x, _ in safety)
        base_hw = max(abs(y) for _, y in safety)
    r3_hl, r3_hw = base_hl, base_hw
    if 'robot3' in names:
        try:
            r3_path = Path(get_package_share_directory('repair_navigation')) / 'params/multi_robot/robot3_safety.yaml'
            if r3_path.is_file():
                r3_poly = yaml.safe_load(r3_path.read_text(encoding='utf-8'))['footprint_m']
                r3_hl = max(abs(x) for x, _ in r3_poly)
                r3_hw = max(abs(y) for _, y in r3_poly)
        except Exception:
            r3_hl, r3_hw = max(base_hl, 0.67), max(base_hw, 0.42)
    for name in names:
        if name == 'robot3':
            footprints[name] = Footprint(r3_hl, r3_hw)
        else:
            footprints[name] = Footprint(base_hl, base_hw)
    return footprints


class EncounterCoordinator(Node):
    def __init__(self, **kwargs):
        super().__init__('encounter_coordinator', **kwargs)
        names = self.declare_parameter('robots', ['']).value
        length = self.declare_parameter('half_length', 0.).value
        width = self.declare_parameter('half_width', 0.).value
        footprints_raw = self.declare_parameter('robot_footprints', '').value
        verified = self.declare_parameter('safety_verified', False).value
        if not verified or len(names) < 2 or len(set(names)) != len(names) or not all(names):
            raise ValueError('At least two distinct robots and verified collision protection are required')
        footprints = _load_default_footprints(names, length, width)
        if footprints_raw:
            parsed = json.loads(footprints_raw)
            for name, dims in parsed.items():
                if name in footprints and len(dims) == 2 and min(dims) > 0:
                    footprints[name] = Footprint(float(dims[0]), float(dims[1]))
        if any(min(fp.half_length, fp.half_width) <= 0 for fp in footprints.values()):
            raise ValueError('Positive Nav2 footprints are required for all robots')
        self.robots = {name: Robot(self, name, footprints[name]) for name in names}
        self.priorities = {}
        self.create_subscription(String, '/control/encounter_priorities', self._on_priorities, 10)
        self.attempted_pairs = set()
        self.session = None
        self.create_timer(.1, self.tick)

    def _on_priorities(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.priorities = {str(k): int(v) for k, v in data.items()}
        except (AttributeError, TypeError, ValueError):
            pass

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
            active_goals = {s.get('goal') for s in status.values() if s.get('goal')}
            self.attempted_pairs = {pair for pair in self.attempted_pairs if pair <= active_goals}
            moving = [
                name for name in self.robots
                if samples[name] is not None
                and status[name].get('phase') == 'moving'
                and not status[name].get('session')
                and status[name].get('goal')
            ]
            for name_a, name_b in combinations(moving, 2):
                goal_a, goal_b = status[name_a]['goal'], status[name_b]['goal']
                pair_key = frozenset((goal_a, goal_b))
                if pair_key in self.attempted_pairs:
                    continue
                first, second = samples[name_a], samples[name_b]
                if not predicted_encounter(first[0], second[0], first[1], second[1], horizon=2.5, margin=MARGIN):
                    continue
                goals = {name_a: goal_a, name_b: goal_b}
                self.attempted_pairs.add(pair_key)
                enc_timing = load_timing().get('encounter') or {}
                self.session = dict(id=uuid4().hex, pair=(name_a, name_b), goals=goals,
                                    phase='hold', deadline=now+float(enc_timing.get('hold_s', 8.)))
                self.send(dict.fromkeys(goals, 'hold'))
                return
            return
        pair = ctx['pair']
        goals = ctx['goals']
        pair_samples = {name: samples[name] for name in pair}
        phase = ctx['phase']
        if phase == 'abort':
            self.send(dict.fromkeys(goals, 'abort'))
            if now > ctx['deadline']:
                self.session = None
            return
        if phase == 'resume':
            pending = [name for name in pair if status[name].get('goal') == goals[name]
                       and status[name].get('session') == ctx['id']
                       and status[name].get('phase') not in ('released', 'inactive')]
            if not pending:
                self.session = None
            elif now > ctx['deadline'] or not all(pair_samples.values()):
                self.abort(now, 'Release was not acknowledged or safety input is stale')
            else:
                self.send(dict.fromkeys(pending, 'resume'))
            return
        bad_sample = [f'{n}:{self.robots[n].last_fail_reason}' for n in pair if not pair_samples.get(n)]
        bad_goal = [n for n in pair if status[n].get('goal') != goals[n] or status[n].get('phase') == 'inactive']
        if now > ctx['deadline'] or bad_sample or bad_goal:
            reason = f'Encounter {phase} aborted (deadline={now > ctx["deadline"]}, bad_sample={bad_sample}, bad_goal={bad_goal})'
            self.abort(now, reason)
            return
        acknowledged = all(status[name].get('session') == ctx['id'] for name in pair)
        if phase == 'hold':
            self.send(dict.fromkeys(goals, 'hold'))
            if not acknowledged or any(status[name]['phase'] != 'holding' for name in pair):
                return
            if not all(map(stopped, pair_samples.values())):
                return
            first, second = pair_samples[pair[0]], pair_samples[pair[1]]
            choice = choose_lateral_yield(first[0], second[0], LocalGrids([first[3], second[3]]),
                                          margin=MARGIN, max_shift=1.6, priorities=self.priorities)
            if choice is None:
                self.abort(now, 'No lateral corridor is confirmed clear')
                return
            mover, peer = choice.robot_id, choice.waiting_robot_id
            start = pair_samples[mover][0]
            enc_timing = load_timing().get('encounter') or {}
            ctx.update(phase='yield', deadline=now+float(enc_timing.get('yield_s', 18.)), mover=mover, peer=peer,
                       path={'start': (start.x, start.y), 'target': (choice.x, choice.y, choice.yaw)},
                       approach_yaw=pair_samples[peer][0].yaw)
        elif phase == 'yield':
            mover, peer = ctx['mover'], ctx['peer']
            self.send({mover: 'yield', peer: 'hold'}, path_for=mover)
            target = ctx['path']['target']
            pose = pair_samples[mover][0]
            error = abs(math.remainder(pose.yaw-target[2], 2.*math.pi))
            if (acknowledged and status[mover]['phase'] == 'parked' and stopped(pair_samples[mover])
                    and status[peer]['phase'] == 'holding' and stopped(pair_samples[peer])
                    and math.hypot(pose.x-target[0], pose.y-target[1]) <= .04 and error <= .05):
                enc_timing = load_timing().get('encounter') or {}
                ctx.update(phase='pass', deadline=now+float(enc_timing.get('pass_s', 25.)))
        elif phase == 'pass':
            mover, peer = ctx['mover'], ctx['peer']
            if not stopped(pair_samples[mover]):
                self.abort(now, 'Parked robot moved during pass')
                return
            if (acknowledged and status[peer]['phase'] in ('passing', 'arrived')
                    and passed(pair_samples[mover][0], pair_samples[peer][0], ctx['approach_yaw'])):
                enc_timing = load_timing().get('encounter') or {}
                ctx.update(phase='resume', deadline=now+float(enc_timing.get('resume_s', 3.)))
                self.send(dict.fromkeys(goals, 'resume'))
            else:
                self.send({mover: 'yield', peer: 'pass'}, path_for=mover)

    def abort(self, now, reason):
        self.get_logger().warning(reason)
        enc_timing = load_timing().get('encounter') or {}
        self.session.update(phase='abort', deadline=now+float(enc_timing.get('abort_s', 2.)))
        self.send(dict.fromkeys(self.session['goals'], 'abort'))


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
