"""Report which /<robot>/move_to action SERVERS answer (clients alone do not count)."""

import json
import sys

import rclpy
from rclpy.action import ActionClient

from repair_interfaces.action import MoveTo


def main():
    robots = sys.argv[1:]
    rclpy.init(args=[])
    node = rclpy.create_node('move_to_server_probe')
    try:
        clients = {r: ActionClient(node, MoveTo, f'/{r}/move_to') for r in robots}
        result = {r: c.wait_for_server(timeout_sec=3.0) for r, c in clients.items()}
        print(json.dumps(result))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
