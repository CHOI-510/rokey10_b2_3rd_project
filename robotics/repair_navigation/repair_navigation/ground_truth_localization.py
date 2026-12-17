"""Publish the map correction from simulator pose and timestamped EKF odometry."""

from bisect import bisect_left
from collections import deque
import math

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


def planar_pose(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    return pose.position.x, pose.position.y, yaw


class GroundTruthLocalization(Node):
    def __init__(self):
        super().__init__("ground_truth_localization")
        self.truth = deque(maxlen=40)
        self.odom = None
        self.published_ns = None
        self.broadcaster = TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "amcl_pose", 10)
        self.create_subscription(Odometry, "ground_truth/odom", self.update_truth, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odometry/filtered", self.update_odom, qos_profile_sensor_data)

    def update_truth(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.truth and stamp <= self.truth[-1][0]:
            if stamp == self.truth[-1][0]:
                return
            self.truth.clear()
            self.odom = None
            self.published_ns = None
        self.truth.append((stamp, planar_pose(msg.pose.pose)))
        self.publish_correction()

    def update_odom(self, msg):
        self.odom = msg
        self.publish_correction()

    def publish_correction(self):
        if self.odom is None or len(self.truth) < 2:
            return
        when = Time.from_msg(self.odom.header.stamp)
        ns = when.nanoseconds
        if ns == self.published_ns or abs(self.get_clock().now().nanoseconds - ns) > 250_000_000:
            return
        times = [stamp for stamp, _ in self.truth]
        if ns < times[0] or ns > times[-1]:
            return
        right = bisect_left(times, ns, lo=1)
        before, start = self.truth[right - 1]
        after, finish = self.truth[right]
        if after - before > 100_000_000:
            return
        fraction = (ns - before) / (after - before)
        x = start[0] + fraction * (finish[0] - start[0])
        y = start[1] + fraction * (finish[1] - start[1])
        yaw = start[2] + fraction * math.remainder(finish[2] - start[2], math.tau)
        odom_x, odom_y, odom_yaw = planar_pose(self.odom.pose.pose)
        angle = math.remainder(yaw - odom_yaw, math.tau)
        c, s = math.cos(angle), math.sin(angle)

        transform = TransformStamped()
        transform.header.stamp = self.odom.header.stamp
        transform.header.frame_id = "map"
        transform.child_frame_id = self.odom.header.frame_id
        transform.transform.translation.x = x - (c * odom_x - s * odom_y)
        transform.transform.translation.y = y - (s * odom_x + c * odom_y)
        transform.transform.rotation.z = math.sin(angle / 2)
        transform.transform.rotation.w = math.cos(angle / 2)
        self.broadcaster.sendTransform(transform)
        pose = PoseWithCovarianceStamped()
        pose.header = transform.header
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        pose.pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.pose.orientation.w = math.cos(yaw / 2)
        self.pose_pub.publish(pose)
        self.published_ns = ns


def main():
    rclpy.init()
    node = GroundTruthLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
