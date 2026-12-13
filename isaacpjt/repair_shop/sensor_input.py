"""Physical navigation inputs for one Isaac Sim 5.1 robot."""
import math

from builtin_interfaces.msg import Time
from sensor_msgs.msg import Imu, JointState


def _stamp(seconds):
    if not math.isfinite(seconds) or not 0 < seconds < 2**31:
        raise ValueError("sensor timestamp outside ROS Time range")
    nanos = round(seconds * 1_000_000_000)
    sec, nanosec = divmod(nanos, 1_000_000_000)
    if nanos <= 0 or sec >= 2**31:
        raise ValueError("sensor timestamp outside ROS Time range")
    return Time(sec=sec, nanosec=nanosec)


def _values(values, count):
    values = [float(value) for value in values]
    if len(values) != count or not all(map(math.isfinite, values)):
        raise ValueError(f"expected {count} finite sensor values")
    return values


def _covariance(variances):
    x, y, z = _values(variances, 3)
    if min(x, y, z) <= 0:
        raise ValueError("IMU variances must be positive")
    return [x, 0., 0., 0., y, 0., 0., 0., z]


def _imu_message(reading, frame, angular_covariance, linear_covariance):
    message = Imu()
    message.header.stamp = _stamp(reading.time)
    message.header.frame_id = frame
    message.orientation_covariance[0] = -1.
    angular = _values((reading.ang_vel_x, reading.ang_vel_y, reading.ang_vel_z), 3)
    linear = _values((reading.lin_acc_x, reading.lin_acc_y, reading.lin_acc_z), 3)
    message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = angular
    (message.linear_acceleration.x, message.linear_acceleration.y,
     message.linear_acceleration.z) = linear
    message.angular_velocity_covariance = angular_covariance
    message.linear_acceleration_covariance = linear_covariance
    return message


def _wheel_names(names):
    names = tuple(names)
    if len(names) != 4 or len(set(names)) != 4 or not all(names):
        raise ValueError("expected four unique wheel DOF names")
    return names


def _wheel_message(seconds, names, positions, velocities, efforts):
    message = JointState()
    message.header.stamp = _stamp(seconds)
    message.name = list(names)
    message.position = _values(positions, len(names))
    message.velocity = _values(velocities, len(names))
    if efforts is not None:
        message.effort = _values(efforts, len(names))
    return message


class SensorInput:
    def __init__(self, *, stage, namespace, robot_prim, articulation_root,
                 imu_parent, imu_frame, wheel_names, angular_velocity_variance,
                 linear_acceleration_variance, publish_hz=30.0):
        import numpy as np
        import rclpy
        from isaacsim.sensors.physics import IMUSensor, _sensor
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics

        self.names = _wheel_names(wheel_names)
        self.angular_covariance = _covariance(angular_velocity_variance)
        self.linear_covariance = _covariance(linear_acceleration_variance)
        namespace = namespace.strip("/")
        if not namespace or not imu_frame or imu_frame.startswith("/"):
            raise ValueError("a robot namespace and relative IMU frame are required")
        if not math.isfinite(publish_hz) or publish_hz <= 0:
            raise ValueError("publish_hz must be finite and positive")
        if not math.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1.0):
            raise ValueError("navigation sensors currently require a meter-scale USD stage")

        robot_path = Sdf.Path(robot_prim)
        robot = stage.GetPrimAtPath(robot_path)
        if not robot or robot_path == Sdf.Path.absoluteRootPath:
            raise ValueError(f"invalid robot prim {robot_prim}")
        for path, schema in ((articulation_root, UsdPhysics.ArticulationRootAPI),
                             (imu_parent, UsdPhysics.RigidBodyAPI)):
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.GetPath().HasPrefix(robot_path) or not prim.HasAPI(schema):
                raise ValueError(f"invalid navigation sensor prim {path}")
        revolute_names = [prim.GetName() for prim in Usd.PrimRange(robot)
                          if prim.IsA(UsdPhysics.RevoluteJoint)]
        if any(revolute_names.count(name) != 1 for name in self.names):
            raise ValueError("each configured wheel must identify one USD revolute joint")

        self.stage = stage
        self.imu_path = imu_parent + "/NavigationImu"
        if stage.GetPrimAtPath(self.imu_path):
            raise ValueError(f"sensor prim already exists at {self.imu_path}")
        self.imu_frame = imu_frame
        self.articulation_root = articulation_root
        self.period = 1.0 / publish_hz
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("isaac_navigation_sensors", namespace="/" + namespace)
        try:
            self.imu_publisher = self.node.create_publisher(Imu, "imu", 20)
            self.wheel_publisher = self.node.create_publisher(JointState, "wheel_states", 20)
            self.imu = IMUSensor(self.imu_path, dt=-1., translation=np.zeros(3),
                                 orientation=np.array([1., 0., 0., 0.]))
            self.imu_interface = _sensor.acquire_imu_sensor_interface()
        except Exception:
            self.close()
            raise
        self.reset()

    def reset(self):
        self.articulation = None
        self.indices = None
        self.last_attempt = None
        self.last_imu_stamp = 0.

    def _read_wheels(self, seconds):
        from isaacsim.core.experimental.prims import Articulation

        if self.articulation is None:
            articulation = Articulation(self.articulation_root)
            names = list(articulation.dof_names)
            if any(names.count(name) != 1 for name in self.names):
                raise ValueError("missing or duplicate wheel DOF in the articulation")
            self.indices = [names.index(name) for name in self.names]
            self.articulation = articulation
        positions = self.articulation.get_dof_positions(dof_indices=self.indices).numpy()[0]
        velocities = self.articulation.get_dof_velocities(dof_indices=self.indices).numpy()[0]
        try:
            efforts = self.articulation.get_dof_projected_joint_forces(
                dof_indices=self.indices).numpy()[0]
            efforts = _values(efforts, len(self.names))
        except (AssertionError, RuntimeError, ValueError):
            efforts = None
        return _wheel_message(seconds, self.names, positions, velocities, efforts)

    def step(self, sim_time):
        if self.node is None or not math.isfinite(sim_time) or sim_time < 0:
            return
        if self.last_attempt is not None and sim_time < self.last_attempt:
            self.reset()
        if sim_time == 0:
            return
        if self.last_attempt is not None and sim_time - self.last_attempt < self.period - 1e-9:
            return
        self.last_attempt = sim_time
        logger = self.node.get_logger()
        try:
            reading = self.imu_interface.get_sensor_reading(
                self.imu_path, use_latest_data=True, read_gravity=True)
            if (reading.is_valid and self.last_imu_stamp < reading.time
                    and -1e-6 <= sim_time - reading.time <= self.period):
                self.imu_publisher.publish(_imu_message(
                    reading, self.imu_frame, self.angular_covariance, self.linear_covariance))
                self.last_imu_stamp = reading.time
        except (RuntimeError, ValueError) as exc:
            logger.warning(f"Invalid navigation IMU sample: {exc}", throttle_duration_sec=2.)
        try:
            self.wheel_publisher.publish(self._read_wheels(sim_time))
        except (AssertionError, RuntimeError, ValueError) as exc:
            self.articulation = None
            logger.warning(f"Wheel encoder unavailable: {exc}", throttle_duration_sec=2.)

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
            self.stage.RemovePrim(self.imu_path)
