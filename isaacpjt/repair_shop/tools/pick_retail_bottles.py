#!/usr/bin/env python3
"""Drive the isolated retail demo through its Detect and ArmLink interfaces."""
import argparse
import math
import time
from uuid import uuid4

import rclpy
from repair_common import names
from repair_interfaces.srv import Detect
from std_msgs.msg import String


def pick(node, detect, arm, replies, item):
    future = detect.call_async(Detect.Request(robot_id='robot1', item=item))
    rclpy.spin_until_future_complete(node, future, timeout_sec=35)
    if not future.done() or not future.result().success:
        raise RuntimeError(f'{item}: camera detection failed')
    pose = future.result().pose
    p, q, stamp = pose.pose.position, pose.pose.orientation, pose.header.stamp
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if pose.header.frame_id != names.base_frame('robot1') or not all(map(math.isfinite, values)):
        raise RuntimeError(f'{item}: invalid detection pose')
    if arm.get_subscription_count() == 0:
        raise RuntimeError('robot1 arm command subscriber unavailable')
    cid = f'retail-{item}-{uuid4().hex[:8]}'
    fields = (cid, 'pick_cv', item, stamp.sec, stamp.nanosec, *values)
    arm.publish(String(data=' '.join(map(str, fields))))
    print(f'{item} {cid} dispatched with camera position {values[:3]} m', flush=True)
    deadline = time.monotonic() + 170
    while cid not in replies and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.5)
    reply = replies.pop(cid, 'fail reply_timeout')
    print(f'{item} {reply}', flush=True)
    if reply != 'ok':
        raise RuntimeError(f'{item}: {reply}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('items', nargs='*', metavar='ITEM',
                        help='Default is washer_fluid followed by engine_oil')
    args = parser.parse_args()
    items = args.items or ['washer_fluid', 'engine_oil']
    if not set(items) <= {'washer_fluid', 'engine_oil'} or len(set(items)) != len(items):
        parser.error('choose each bottle at most once')
    rclpy.init()
    node = rclpy.create_node('retail_tray_bottles')
    replies = {}

    def on_reply(msg):
        cid, _, result = msg.data.partition(' ')
        if result:
            replies[cid] = result

    node.create_subscription(String, names.ns('robot1', names.ARM_RESULT), on_reply, 10)
    arm = node.create_publisher(String, names.ns('robot1', names.ARM_CMD), 10)
    detect = node.create_client(Detect, names.DETECT)
    try:
        if not detect.wait_for_service(timeout_sec=15):
            raise RuntimeError('/vision/detect unavailable')
        for item in items:
            pick(node, detect, arm, replies, item)
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from exc
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
