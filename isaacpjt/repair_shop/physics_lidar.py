"""Publish one planar scan of the live PhysX collision scene per robot."""
import math

import numpy as np

from omni.physx import get_physx_scene_query_interface
from pxr import Gf
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from arm_link import _live_mesh_points_world, q_rot, toolbox_slot_seated, world_pose
from physics_lidar_noise import add_distance_noise
from shop_config import load_common


def _build_directions(beam_count):
    step = math.tau / beam_count
    return [(math.cos(-math.pi + i * step), math.sin(-math.pi + i * step))
            for i in range(beam_count)]


class PhysicsLidar:
    BEAM_COUNT = 360
    PERIOD = 0.1
    RANGE_MIN = 0.15
    RANGE_MAX = 20.0
    ANGLE_INCREMENT = math.tau / BEAM_COUNT
    DIRECTIONS = _build_directions(BEAM_COUNT)

    def __init__(self, node, stage, robot, noise_sigma=0.0, *, arm=None):
        self.arm = arm
        self.footprint = np.asarray(load_common('safety/navigation.yaml')['footprint_m'], dtype=float)
        self.root = robot['prim']
        self.chassis = f'{self.root}/chassis_link'
        self.sensor = f'{self.chassis}/RtxLidar'
        laser_tf = stage.GetPrimAtPath(f'{robot["graph"]}/LaserTF')
        self.frame = (laser_tf.GetAttribute('inputs:childFrameId').Get() if laser_tf
                      else robot.get('standalone_laser_frame'))
        if not stage.GetPrimAtPath(self.sensor) or not self.frame:
            raise ValueError(f'{robot["name"]}: PhysX scan requires the lidar mount and LaserTF frame')
        self.publisher = node.create_publisher(LaserScan, f'/{robot["name"]}/scan', qos_profile_sensor_data)
        self.query = get_physx_scene_query_interface()
        self.noise_sigma = noise_sigma
        self.next_scan = 0.0
        self.previous_time = 0.0

    def _inside_footprint(self, points):
        edges = np.roll(self.footprint, -1, axis=0) - self.footprint
        offsets = np.atleast_2d(points)[:, None, :] - self.footprint
        cross = edges[:, 0] * offsets[..., 1] - edges[:, 1] * offsets[..., 0]
        return bool(np.all(cross >= 0) or np.all(cross <= 0))

    def _footprint_exits(self, origin):
        """Distance along each beam from the sensor to the footprint boundary.

        A return at or before this distance lies inside the footprint, which replaces one
        polygon test per hit with a float comparison. Returns None when that shortcut does not
        hold (sensor outside the footprint, or a footprint that is not strictly convex).
        """
        start = self.footprint
        edge = np.roll(start, -1, axis=0) - start
        following = np.roll(edge, -1, axis=0)
        turn = edge[:, 0] * following[:, 1] - edge[:, 1] * following[:, 0]
        offset = np.asarray(origin, dtype=float) - start
        side = edge[:, 0] * offset[:, 1] - edge[:, 1] * offset[:, 0]
        if not ((np.all(turn > 0) or np.all(turn < 0)) and (np.all(side > 0) or np.all(side < 0))):
            return None
        beams = np.asarray(self.DIRECTIONS, dtype=float)
        closing = beams[:, None, 0] * edge[None, :, 1] - beams[:, None, 1] * edge[None, :, 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            along = side[None, :] / closing
        return np.where(along > 0, along, np.inf).min(axis=1)

    def _seated_bodies(self, chassis_position, axes):
        if self.arm is None or self.arm.cfg.get('tray_profile') != 'pocket':
            return set()
        loads = [self.arm.held, *self.arm.toolbox_slots.values()]
        loads = [load for load in loads if load.get('toolbox_slot_body_offset') is not None]
        if not loads or not self.arm.readiness()['stowed']:
            return set()
        bodies = set()
        for load in loads:
            if toolbox_slot_seated(self.arm.rcfg, load):
                vertices = _live_mesh_points_world(load['item'])
                if vertices is not None and self._inside_footprint((vertices - chassis_position) @ axes):
                    bodies.add(load['item_rb'])
        return bodies

    def step(self, sim_time):
        if sim_time < self.previous_time:
            self.next_scan = sim_time
        self.previous_time = sim_time
        if sim_time + 1e-6 < self.next_scan:
            return
        self.next_scan = sim_time + self.PERIOD
        sensor_pose = world_pose(self.sensor)
        chassis_pose = world_pose(self.chassis)
        if sensor_pose is None or chassis_pose is None:
            return

        origin = Gf.Vec3f(*sensor_pose[0])
        # The shared scene publishes an unrotated laser frame under base_link.
        axis_x = q_rot(chassis_pose[1], [1.0, 0.0, 0.0])
        axis_y = q_rot(chassis_pose[1], [0.0, 1.0, 0.0])
        axes = np.column_stack((axis_x, axis_y))
        sensor_xy = (sensor_pose[0] - chassis_pose[0]) @ axes
        msg = LaserScan()
        msg.header.frame_id = self.frame
        msg.header.stamp.sec = int(sim_time)
        msg.header.stamp.nanosec = int((sim_time - int(sim_time)) * 1e9)
        msg.angle_min = -math.pi
        msg.angle_max = -math.pi + (self.BEAM_COUNT - 1) * self.ANGLE_INCREMENT
        msg.angle_increment = self.ANGLE_INCREMENT
        msg.range_min = self.RANGE_MIN
        msg.range_max = self.RANGE_MAX
        msg.scan_time = self.PERIOD

        ranges = []
        own_prefix = f'{self.root}/'
        exits = self._footprint_exits(sensor_xy)
        for index, (x, y) in enumerate(self.DIRECTIONS):
            direction = Gf.Vec3f(*(x * axis_x + y * axis_y))
            distance = math.inf
            footprint_exit = None if exits is None else float(exits[index])

            def record(hit):
                nonlocal distance
                hit_distance = hit.distance
                if hit_distance >= distance or hit_distance < self.RANGE_MIN:
                    return True
                # Ignore all returns inside the robot footprint.
                if footprint_exit is not None:
                    if hit_distance <= footprint_exit:
                        return True
                elif self._inside_footprint(sensor_xy + hit_distance * np.array([x, y])):
                    return True
                hit_path = str(hit.rigid_body)
                if hit_path != self.root and not hit_path.startswith(own_prefix):
                    distance = hit_distance
                return True

            self.query.raycast_all(origin, direction, self.RANGE_MAX, record)
            ranges.append(distance)
        msg.ranges = add_distance_noise(ranges, self.noise_sigma, self.RANGE_MIN, self.RANGE_MAX)
        self.publisher.publish(msg)
