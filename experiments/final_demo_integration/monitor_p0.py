import time
import rclpy
from repair_interfaces.msg import SystemStatus

rclpy.init()
node = rclpy.create_node('final_demo_p0_monitor')
state = None
def callback(message):
    global state
    state = message

subscription = node.create_subscription(SystemStatus, '/control/status', callback, 10)
deadline = time.monotonic() + 300
previous = None
exit_code = 1
try:
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        if state is None or not state.tasks:
            continue
        task = state.tasks[0]
        if (task.state, task.step) != previous:
            previous = task.state, task.step
            print(task.task_id, task.state, task.step, flush=True)
        if task.state in (3, 4, 6):
            exit_code = 0 if task.state == 3 else 1
            print([(item.item, item.count) for item in state.inventory], flush=True)
            break
finally:
    node.destroy_node()
    rclpy.shutdown()
raise SystemExit(exit_code)
