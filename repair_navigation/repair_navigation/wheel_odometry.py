"""JointState-to-Odometry node. Publishes no TF; EKF owns odom->base_link."""
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from .wheel_kinematics import (
    MecanumKinematics, classify_interval, integrate_body_twist, reorder_joint_values,
    validate_wheel_names,
)


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        names = self.declare_parameter('wheel_names', Parameter.Type.STRING_ARRAY).value
        matrix = self.declare_parameter('wheel_rate_matrix', Parameter.Type.DOUBLE_ARRAY).value
        self.max_dt = float(self.declare_parameter('max_dt', 0.5).value)
        self.prefer_position_deltas = self.declare_parameter('prefer_position_deltas', False).value
        self.odom_frame = self.declare_parameter('odom_frame_id', 'odom').value
        self.base_frame = self.declare_parameter('base_frame_id', 'base_link').value
        self.pose_variance = self.declare_parameter(
            'pose_covariance_diagonal', [0.1, 0.1, 1e6, 1e6, 1e6, 0.1]).value
        self.twist_variance = self.declare_parameter(
            'twist_covariance_diagonal', [0.1, 0.1, 1e6, 1e6, 1e6, 0.1]).value
        try:
            self.wheel_names = validate_wheel_names(names)
            self.kinematics = MecanumKinematics(matrix)
            if not math.isfinite(self.max_dt) or self.max_dt <= 0:
                raise ValueError('max_dt must be finite and positive')
            if len(self.pose_variance) != 6 or len(self.twist_variance) != 6:
                raise ValueError('pose/twist covariance diagonals must contain six values')
            if any(not math.isfinite(float(v)) or float(v) <= 0
                   for v in (*self.pose_variance, *self.twist_variance)):
                raise ValueError('pose/twist covariance values must be finite and positive')
        except (TypeError, ValueError) as exc:
            raise RuntimeError(
                f'Invalid wheel odometry configuration: {exc}. '
                'Set actual wheel_names and 4x3 wheel_rate_matrix before enabling sensor_odom.') from exc

        self.reset_odometry()
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True),
            post_callback=self.reset_odometry,
        )
        self.publisher = self.create_publisher(Odometry, 'wheel/odom', 10)
        self.subscription = self.create_subscription(JointState, 'wheel_states', self.on_joint_state, 20)

    def reset_odometry(self, _jump=None):
        self.last_stamp = None
        self.last_positions = None
        self.baseline_valid = False
        self.x = self.y = self.yaw = 0.0

    @staticmethod
    def stamp_seconds(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def on_joint_state(self, msg):
        stamp = self.stamp_seconds(msg.header.stamp)
        if stamp <= 0 or not 0 <= msg.header.stamp.nanosec < 1_000_000_000:
            self.baseline_valid = False
            return
        if self.get_parameter('use_sim_time').value:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now <= 0 or abs(now - stamp) > self.max_dt:
                return  # stale or implausibly far ahead of /clock
        interval_status, dt = classify_interval(self.last_stamp, stamp, self.max_dt)
        if interval_status == 'backward':
            return  # measured timestamp alone cannot reset the ROS clock epoch
        if interval_status == 'excessive' or not self.baseline_valid:
            dt = None

        try:
            positions = (reorder_joint_values(msg.name, msg.position, self.wheel_names)
                         if msg.position else None)
            if msg.velocity and not (self.prefer_position_deltas and positions is not None):
                rates = reorder_joint_values(msg.name, msg.velocity, self.wheel_names)
            elif positions is not None:
                if dt is None or self.last_positions is None:
                    self.last_stamp, self.last_positions = stamp, positions
                    self.baseline_valid = True
                    return
                delta = positions - self.last_positions
                if self.prefer_position_deltas:
                    # Isaac reports wrapped angles. Its velocity is unsuitable as
                    # odometry at rest, but can disambiguate turns across a sample gap.
                    reference = (reorder_joint_values(msg.name, msg.velocity, self.wheel_names)*dt
                                 if msg.velocity else (0.0,)*len(delta))
                    delta = [
                        travel - math.tau*round((travel - expected)/math.tau)
                        for travel, expected in zip(delta, reference)
                    ]
                    rates = [travel/dt for travel in delta]
                else:
                    rates = delta / dt
            else:
                raise ValueError('need four wheel velocities or positions')
            vx, vy, wz = self.kinematics.forward(rates)
            if dt is not None:
                self.x, self.y, self.yaw = integrate_body_twist(
                    self.x, self.y, self.yaw, vx, vy, wz, dt)
        except ValueError as exc:
            self.baseline_valid = False
            self.last_positions = None
            self.get_logger().warning(f'Ignoring invalid wheel_states: {exc}',
                                      throttle_duration_sec=2.0)
            return

        self.last_stamp, self.last_positions = stamp, positions
        self.baseline_valid = True
        self.publish(msg, vx, vy, wz)

    def publish(self, joint_state, vx, vy, wz):
        odom = Odometry()
        odom.header = joint_state.header
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        for i, value in enumerate(self.pose_variance):
            odom.pose.covariance[i * 7] = float(value)
        for i, value in enumerate(self.twist_variance):
            odom.twist.covariance[i * 7] = float(value)
        self.publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WheelOdometry()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        if node is not None and not rclpy.ok():
            return
        print(str(exc))
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
