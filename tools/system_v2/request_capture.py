"""Standalone client of the same Detect service used by control."""

def run_capture(robot_id, item):
    import rclpy
    from repair_common.names import DETECT
    from repair_interfaces.srv import Detect

    rclpy.init()
    node = rclpy.create_node('repair_capture_cli')
    try:
        client = node.create_client(Detect, DETECT)
        if not client.wait_for_service(timeout_sec=5.0):
            node.get_logger().error(f'{DETECT} unavailable')
            return 1
        future = client.call_async(Detect.Request(robot_id=robot_id, item=item))
        rclpy.spin_until_future_complete(node, future, timeout_sec=75.0)
        if not future.done():
            node.get_logger().error('Detect timed out')
            return 1
        response = future.result()
        if not response.success:
            node.get_logger().error('Detect failed')
            return 1
        print(response.pose)
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
