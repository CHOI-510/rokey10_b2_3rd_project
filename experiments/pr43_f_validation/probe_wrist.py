"""Check live wrist packets without invoking detection or commanding any robot."""
import argparse
from threading import Thread
from time import monotonic

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from repair_common import names
from repair_vision.detect_server import Snapshot, decode_depth_image, decode_rgb_image, stamp_ns


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--robot', required=True, action='append')
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node('pr43_probe_wrist')
    snapshots = {robot: Snapshot(node, robot, node.default_callback_group) for robot in args.robot}
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = Thread(target=executor.spin)
    worker.start()
    try:
        start = node.get_clock().now().nanoseconds
        deadline = monotonic() + args.timeout
        for robot, snapshot in snapshots.items():
            frame = snapshot.wait(start, max(0.0, deadline - monotonic()))
            rgb, depth = decode_rgb_image(frame['rgb']), decode_depth_image(frame['depth'])
            info, tf = frame['info'], frame['tf']
            assert rgb.shape[:2] == depth.shape == (info.height, info.width)
            assert info.k[0] > 0 and info.k[4] > 0
            assert all(frame[key].header.frame_id == names.ISAAC_WRIST_OPTICAL for key in ('rgb', 'depth', 'info'))
            assert all(stamp_ns(sample) == stamp_ns(info) for sample in frame.values())
            q = tf.transform.rotation
            assert np.isclose(np.linalg.norm([q.x, q.y, q.z, q.w]), 1.0, atol=1e-3)
            valid = depth[np.isfinite(depth) & (depth > 0)]
            assert valid.size
            print(f'PASS {robot}: {info.width}x{info.height}, {valid.size} valid depth px, '
                  f'median {np.median(valid):.3f} m, observation ROS stamp {stamp_ns(info)} ns')
    finally:
        executor.shutdown()
        worker.join()
        for snapshot in snapshots.values():
            snapshot.close(node)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
