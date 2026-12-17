"""Standalone client of the production Detect and PickPlace contracts."""

def run_capture(robot_id, item, *, pick=False):
    import rclpy
    from repair_common.names import DETECT, PICK_PLACE, ns
    from repair_interfaces.srv import Detect

    rclpy.init()
    node = rclpy.create_node('repair_capture_cli')
    try:
        client = node.create_client(Detect, DETECT)
        if not client.wait_for_service(timeout_sec=5.0):
            node.get_logger().error(f'{DETECT} unavailable')
            return 1
        future = client.call_async(Detect.Request(robot_id=robot_id, item=item))
        rclpy.spin_until_future_complete(node, future, timeout_sec=100.0)
        if not future.done():
            node.get_logger().error('Detect timed out')
            return 1
        response = future.result()
        if not response.success:
            node.get_logger().error('Detect failed')
            return 1
        if pick:
            return _run_pick(node, ns(robot_id, PICK_PLACE), item, response.pose)
        print(response.pose)
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _run_pick(node, topic, item, pose):
    import rclpy
    from rclpy.action import ActionClient
    from repair_interfaces.action import PickPlace

    client = ActionClient(node, PickPlace, topic)
    try:
        if not client.wait_for_server(timeout_sec=2.0):
            node.get_logger().error(f'{topic} unavailable')
            return 1
        future = client.send_goal_async(PickPlace.Goal(mode=PickPlace.Goal.PICK, item=item, pose=pose))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if not future.done():
            node.get_logger().error('PickPlace goal acceptance unconfirmed')
            return 1
        handle = future.result()
        if not handle.accepted:
            node.get_logger().error('PickPlace goal rejected')
            return 1
        result = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(node, result, timeout_sec=270.0)
        finally:
            if not result.done() and rclpy.ok():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                if cancel.done():
                    rclpy.spin_until_future_complete(node, result, timeout_sec=95.0)
        if not result.done():
            node.get_logger().error('PickPlace result unconfirmed')
            return 1
        outcome = result.result().result
        print(outcome.message)
        return 0 if outcome.success else 1
    finally:
        client.destroy()
