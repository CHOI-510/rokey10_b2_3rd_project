"""Publish one planar scan of the live PhysX collision scene per robot."""
import math

from omni.physx import get_physx_scene_query_interface
from pxr import Gf
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from arm_link import q_rot, world_pose
from physics_lidar_noise import add_distance_noise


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

    def __init__(self, node, stage, robot, noise_sigma=0.0):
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
        for x, y in self.DIRECTIONS:
            direction = Gf.Vec3f(*(x * axis_x + y * axis_y))
            distance = math.inf

            def record(hit):
                nonlocal distance
                hit_path = str(hit.rigid_body)
                is_self = hit_path == self.root or hit_path.startswith(own_prefix)
                if not is_self and hit.distance >= self.RANGE_MIN:
                    distance = min(distance, hit.distance)
                return True

            self.query.raycast_all(origin, direction, self.RANGE_MAX, record)
            ranges.append(distance)
        msg.ranges = add_distance_noise(ranges, self.noise_sigma, self.RANGE_MIN, self.RANGE_MAX)
        self.publisher.publish(msg)
