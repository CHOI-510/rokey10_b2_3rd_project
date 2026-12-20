import os,time,json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, Imu, JointState
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger

rclpy.init(); n=Node('three_nav_readonly_probe'); seen={}; clock=[0.]; rs=('robot1','robot2','robot3')
n.create_subscription(Clock,'/clock',lambda m:clock.__setitem__(0,m.clock.sec+m.clock.nanosec/1e9),qos_profile_sensor_data)
for r in rs:
 for topic,typ in [('scan',LaserScan),('imu',Imu),('wheel_states',JointState),('lidar/odom',Odometry),('odometry/filtered',Odometry)]:
  n.create_subscription(typ,f'/{r}/{topic}',lambda m,r=r,topic=topic:seen.__setitem__((r,topic),time.monotonic()),qos_profile_sensor_data)
clients={r:n.create_client(GetParameters,f'/{r}/controller_server/get_parameters') for r in rs}
gates={r:n.create_client(Trigger,f'/{r}/move_to_server/drive_ready') for r in rs}
def wait(predicate,seconds):
 end=time.monotonic()+seconds
 while rclpy.ok() and not predicate():
  if time.monotonic()>end: raise TimeoutError('three-robot sensor/controller readiness timeout')
  rclpy.spin_once(n,timeout_sec=.1)
try:
 wait(lambda:clock[0]>25 and len(seen)==15 and all(c.service_is_ready() for c in clients.values()) and all(c.service_is_ready() for c in gates.values()),180)
 names=['FollowPath.vx_max','FollowPath.vx_min','FollowPath.vy_max','FollowPath.PathAngleCritic.cost_weight','FollowPath.PreferForwardCritic.cost_weight','goal.xy_goal_tolerance']
 results={}
 for r in rs:
  q=GetParameters.Request(); q.names=names; fut=clients[r].call_async(q); wait(fut.done,10)
  values=[v.double_value for v in fut.result().values]
  g=gates[r].call_async(Trigger.Request()); wait(g.done,10)
  results[r]={'parameters':dict(zip(names,values)),'drive_ready':g.result().success,'gate_reason':g.result().message,'topics_seen':[k[1] for k in seen if k[0]==r]}
  print(r,json.dumps(results[r]),flush=True)
 Path(os.environ['EXPERIMENT_RUN_DIR'],'observations.json').write_text(json.dumps(results,indent=2)+'\n')
 if not (results['robot1']['parameters']==results['robot2']['parameters']==results['robot3']['parameters']): raise RuntimeError('controller parameters differ')
finally:
 n.destroy_node(); rclpy.shutdown()
