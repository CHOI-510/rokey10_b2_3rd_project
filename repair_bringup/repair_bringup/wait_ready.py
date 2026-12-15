"""up.launch.py 순서 게이트 · 지정 토픽에 메시지가 한 번씩 들어올 때까지 기다렸다가 0 으로 끝난다.

  ros2 run repair_bringup wait_ready --topics /clock /robot1/scan --timeout 300
Isaac 이 Play 되어 /clock · 로봇 센서가 나오기 시작해야 Nav2 · 팔 서버 · 비전을 켠다 (예전엔 사람이 보고 다음 터미널).
시간 초과면 1 (up.launch.py 가 뒤 단계를 켜지 않고 이유를 찍는다).
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument('--topics', nargs='+', required=True)
    p.add_argument('--timeout', type=float, default=300.0)
    a, ros_args = p.parse_known_args(argv if argv is not None else sys.argv[1:])
    rclpy.init(args=ros_args)
    node = Node('wait_ready')
    pending, subs = set(a.topics), []
    start = last_note = time.monotonic()

    def got(topic):
        def cb(_msg):
            if topic in pending:
                pending.discard(topic)
                node.get_logger().info(f'준비됨 {topic} ({time.monotonic() - start:.0f}s)')
        return cb

    try:
        while pending and time.monotonic() - start < a.timeout:
            types = dict(node.get_topic_names_and_types())
            for t in [t for t in pending if t in types and t not in {s.topic_name for s in subs}]:
                subs.append(node.create_subscription(get_message(types[t][0]), t, got(t), qos_profile_sensor_data))
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.monotonic() - last_note > 15:
                last_note = time.monotonic()
                node.get_logger().info(f'기다리는 중 ({last_note - start:.0f}s): {sorted(pending)} · Isaac Play 했는지 · 같은 ROS_DOMAIN_ID 인지')
        if pending:
            node.get_logger().error(f'{a.timeout:.0f}s 안에 안 들어옴: {sorted(pending)} → 다음 단계를 켜지 않음')
            return 1
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
