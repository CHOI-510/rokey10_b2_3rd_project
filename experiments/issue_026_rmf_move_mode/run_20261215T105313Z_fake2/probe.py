import time, rclpy
from repair_interfaces.srv import Summon
rclpy.init(); n = rclpy.create_node('probe_mode')
c = n.create_client(Summon, '/robot/summon'); assert c.wait_for_service(timeout_sec=60)
time.sleep(20)
for place in ('tool_rack_wait',):
    end = time.monotonic() + 60
    while time.monotonic() < end:
        f = c.call_async(Summon.Request(robot_id='robot2', location=place)); rclpy.spin_until_future_complete(n, f, timeout_sec=20)
        if f.result() and f.result().accepted: print('ACCEPTED', place, flush=True); break
        time.sleep(1)
time.sleep(90)
