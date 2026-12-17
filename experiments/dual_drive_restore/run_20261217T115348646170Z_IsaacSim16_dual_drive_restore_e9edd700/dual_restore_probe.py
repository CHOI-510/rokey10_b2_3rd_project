import csv, math, os, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger
from repair_interfaces.action import MoveTo
from rosgraph_msgs.msg import Clock

rclpy.init(); n=Node('dual_restore_probe'); out=Path(os.environ['EXPERIMENT_RUN_DIR'])
poses={}; clock=[0.]; t0=time.monotonic()
f=(out/'measurements.csv').open('w',buffering=1); w=csv.writer(f)
w.writerow(['wall_s','sim_s','robot','x_m','y_m','yaw_rad'])
def pose(r,m):
 p=m.pose.position; q=m.pose.orientation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)); poses[r]=(p.x,p.y,yaw)
 w.writerow([time.monotonic()-t0,clock[0],r,p.x,p.y,yaw])
for r in ('robot1','robot2'):
 n.create_subscription(PoseStamped,f'/{r}/sim_gt_pose',lambda m,r=r:pose(r,m),10)
n.create_subscription(Clock,'/clock',lambda m:clock.__setitem__(0,m.clock.sec+m.clock.nanosec/1e9),qos_profile_sensor_data)
clients={r:ActionClient(n,MoveTo,f'/{r}/move_to') for r in ('robot1','robot2')}
gates={r:n.create_client(Trigger,f'/{r}/move_to_server/drive_ready') for r in clients}
def wait(fn,timeout):
 end=time.monotonic()+timeout
 while rclpy.ok() and not fn():
  if time.monotonic()>end: raise TimeoutError('wait timed out')
  rclpy.spin_once(n,timeout_sec=.1)
try:
 wait(lambda:clock[0]>25 and len(poses)==2 and all(c.server_is_ready() for c in clients.values()) and all(g.service_is_ready() for g in gates.values()),150)
 for r,g in gates.items():
  end=time.monotonic()+35
  while time.monotonic()<end:
   fut=g.call_async(Trigger.Request()); wait(fut.done,5)
   if fut.result().success: break
  else: raise RuntimeError(r+' drive gate not ready')
 # The two initial poses are separated by 2.5 m; each goal is 1 m north.
 for r in ('robot1','robot2'):
  x,y,_=poses[r]; start=(x,y)
  sent=clients[r].send_goal_async(MoveTo.Goal(x=x,y=y+1.0,yaw=math.pi/2,mode='FINAL')); wait(sent.done,10)
  h=sent.result()
  if not h.accepted: raise RuntimeError(r+' goal rejected')
  result=h.get_result_async()
  try: wait(result.done,200)
  except BaseException:
   cf=h.cancel_goal_async(); wait(cf.done,5); raise
  res=result.result(); print(r,'start',start,'goal',(x,y+1.0),'status',res.status,'success',res.result.success,flush=True)
  if res.status!=4 or not res.result.success: raise RuntimeError(r+' short drive failed')
finally:
 f.close(); n.destroy_node(); rclpy.shutdown()
