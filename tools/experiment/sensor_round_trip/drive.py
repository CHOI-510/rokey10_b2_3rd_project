import csv
import importlib.util
import json
import yaml
import math
import os
import time
from scipy.ndimage import map_coordinates
from realign_table_surface import scan_points, scan_refinement
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from repair_interfaces.action import MoveTo
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

spec = importlib.util.spec_from_file_location(
    'odom_compare', 'robotics/repair_navigation/repair_navigation/tools/odom_compare.py')
compare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(compare)
run = Path(os.environ['EXPERIMENT_RUN_DIR'])
log = Path(os.environ['DRIVE_NAV_LOG'])
log_offset = log.stat().st_size
series = {name: [] for name in compare.SERIES}
rows = []
monitored = []
estimates = []
scan_rows = []
scan_snapshots = {}
matcher = None
last_scan_stamp = None
planned = []
health_rows = []
fresh = {}
runs = []
locations = yaml.safe_load(Path('repair_common/config/locations.yaml').read_text())['locations']
robots = yaml.safe_load(Path('repair_common/config/robots.yaml').read_text())['robots']
locations = yaml.safe_load(Path('repair_common/config/locations.yaml').read_text())['locations']
spawn = tuple(locations[robots['robot1']['home']][axis] for axis in ('x', 'y', 'yaw'))
legs = []
scan = None
scans = []
static_map = {}
alignments = []
scan_received = 0.0
ekf_speed = math.inf
ekf_turn = math.inf
command_speed = 0.0
last_command = 0.0
mode = ''
phase = 'preflight'

def stamp(value):
    return value.sec + value.nanosec / 1e9

def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))

def pose(name, msg):
    global ekf_speed, ekf_turn
    p = msg.pose.pose
    series[name].append((stamp(msg.header.stamp), p.position.x, p.position.y, yaw(p.orientation)))
    if name != 'amcl_pose':
        v = msg.twist.twist
        speed = math.hypot(v.linear.x, v.linear.y)
        rows.append((phase, name, stamp(msg.header.stamp), v.linear.x, v.linear.y, speed, v.angular.z))
        if name == 'filtered':
            touch('ekf',msg)
            ekf_speed, ekf_turn = speed, abs(v.angular.z)

def update_scan(msg):
    global scan, scan_received
    scan, scan_received = msg, time.monotonic()
    scans.append(msg)
    del scans[:-10]

def command(msg):
    global command_speed, last_command
    command_speed = math.hypot(msg.linear.x, msg.linear.y)
    last_command = time.monotonic()
    rows.append((phase, 'cmd_vel', now(), msg.linear.x, msg.linear.y, command_speed, msg.angular.z))

def now():
    return node.get_clock().now().nanoseconds / 1e9

def transform(target, source):
    tf = buffer.lookup_transform(target, source, Time())
    return tf.transform.translation, yaw(tf.transform.rotation), stamp(tf.header.stamp)

def map_pose():
    p, heading, stamp_s = transform('map', 'base_link')
    if not -0.05 <= now() - stamp_s <= 0.35:
        raise RuntimeError('map TF stamp outside Drive Gate freshness window')
    return p.x, p.y, heading

def safety_snapshot():
    x,y,heading = map_pose()
    now_sim = now()
    for key in ('imu','wheel_states','ekf'):
        data = fresh.get(key)
        if data is None or not -0.05 <= now_sim-data[0] <= 0.35 or time.monotonic()-data[1] > 0.35:
            raise RuntimeError(f'{key} freshness check failed')
    if scan is None or time.monotonic()-scan_received > 0.35 or not -0.05 <= now_sim-stamp(scan.header.stamp) <= 0.35:
        raise RuntimeError('LiDAR scan unavailable or stale')
    p, angle, _ = transform('base_link',scan.header.frame_id)
    c,s = math.cos(angle),math.sin(angle)
    hits = 0
    nearest = math.inf
    for index,d in enumerate(scan.ranges):
        if not math.isfinite(d) or not scan.range_min <= d <= scan.range_max:
            continue
        bearing=scan.angle_min+index*scan.angle_increment
        sx,sy=d*math.cos(bearing),d*math.sin(bearing)
        px,py=p.x+c*sx-s*sy,p.y+s*sx+c*sy
        nearest=min(nearest,math.hypot(px,py))
        if -0.56 <= px <= 0.66 and abs(py) <= 0.50:
            hits += 1
    health_rows.append((phase,now_sim, *(now_sim-fresh[key][0] for key in ('imu','wheel_states','ekf')),
                        now_sim-stamp(scan.header.stamp),hits,nearest))
    estimates.append((now_sim,x,y,heading))
    global matcher, last_scan_stamp
    if 'grid' in static_map and stamp(scan.header.stamp) != last_scan_stamp:
        scan_time = Time.from_msg(scan.header.stamp)
        try:
            t = buffer.lookup_transform('map', 'base_link', scan_time).transform
        except TransformException:
            return x,y,heading
        last_scan_stamp = stamp(scan.header.stamp)
        if matcher is None:
            matcher = scan_refinement.ScanRefinement(static_map['grid'], (-4.097,-11.083,7.463,-9.151))
        points = scan_points(scan, (p.x,p.y,angle))
        world = points @ scan_refinement.rotation(yaw(t.rotation)).T + [t.translation.x,t.translation.y]
        ij = (world-matcher.origin)/matcher.resolution-.5
        residuals = abs(map_coordinates(matcher.field,ij[:,::-1].T,order=1,mode='constant',cval=.75))
        scan_snapshots[str(len(scan_rows))] = np.r_[last_scan_stamp, t.translation.x,
                            t.translation.y, yaw(t.rotation), points.ravel()]
        scan_rows.append((last_scan_stamp, now_sim-transform('map','base_link')[2], len(points),
                         float(np.mean(residuals<.08)), float(np.mean(residuals<.14))))

    return x,y,heading

def ready(seconds):
    until=time.monotonic()+seconds
    last_sample=0.0
    while time.monotonic()<until:
        spin()
        if time.monotonic()-last_sample>0.1:
            safety_snapshot()
            last_sample=time.monotonic()
        if fault:=new_gate_fault():
            raise RuntimeError(fault)

def touch(key,msg):
    fresh[key]=(stamp(msg.header.stamp),time.monotonic())

def record_plan(msg):
    if msg.header.frame_id!='map' or not msg.poses:
        return
    t=now()
    for i,p in enumerate(msg.poses):
        planned.append((phase,t,i,p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation)))

def plan_to(target):
    goal=ComputePathToPose.Goal()
    goal.goal=PoseStamped()
    goal.goal.header.frame_id='map'
    goal.goal.header.stamp=node.get_clock().now().to_msg()
    goal.goal.pose.position.x=target['x']
    goal.goal.pose.position.y=target['y']
    goal.goal.pose.orientation.z=math.sin(target['yaw']/2)
    goal.goal.pose.orientation.w=math.cos(target['yaw']/2)
    f=planner.send_goal_async(goal)
    rclpy.spin_until_future_complete(node,f,timeout_sec=5)
    if not f.done() or not f.result().accepted:
        raise RuntimeError('Nav2 preflight planner goal unavailable')
    h=f.result()
    res=h.get_result_async()
    rclpy.spin_until_future_complete(node,res,timeout_sec=8)
    if not res.done():
        h.cancel_goal_async()
        raise RuntimeError('Nav2 preflight planner timed out')
    value=res.result()
    if value.status != GoalStatus.STATUS_SUCCEEDED or not value.result.path.poses:
        raise RuntimeError('Nav2 could not plan a route to the configured target')
    record_plan(value.result.path)

def new_gate_fault():
    with log.open() as file:
        file.seek(log_offset)
        return next((line.strip() for line in file if 'Drive blocked:' in line), None)

def spin():
    rclpy.spin_once(node, timeout_sec=0.03)

def settled(timeout):
    deadline = time.monotonic() + timeout
    stable = None
    while time.monotonic() < deadline:
        spin()
        steady = (ekf_speed < 0.02 and ekf_turn < 0.03
                  and (command_speed < 0.02 or time.monotonic()-last_command > 0.35))
        if steady:
            stable = stable if stable is not None else time.monotonic()
            if time.monotonic() - stable >= 1:
                return now()
        else:
            stable = None
    raise RuntimeError('standstill not confirmed')

def endpoint_metrics():
    raw = {name: compare.normalize_samples(data) for name, data in series.items()}
    results = []
    for label, start, end in legs:
        gt_start = compare.interpolate_pose(raw['ground_truth'], start)
        gt_end = compare.interpolate_pose(raw['ground_truth'], end)
        if gt_start is None or gt_end is None:
            continue
        for name in ('ground_truth', 'wheel_odom', 'filtered'):
            a = compare.interpolate_pose(raw[name], start)
            b = compare.interpolate_pose(raw[name], end)
            if a is None or b is None:
                continue
            end_aligned = compare.align_pose(b, a, gt_start)
            dx, dy = end_aligned[0]-gt_start[0], end_aligned[1]-gt_start[1]
            c, s = math.cos(gt_start[2]), math.sin(gt_start[2])
            results.append((label, name, start, end, math.hypot(dx, dy), c*dx+s*dy, -s*dx+c*dy,
                            math.degrees(compare.wrap_angle(end_aligned[2]-gt_start[2])),
                            math.hypot(end_aligned[0]-gt_end[0], end_aligned[1]-gt_end[1]),
                            math.degrees(compare.wrap_angle(end_aligned[2]-gt_end[2]))))
    with (run/'leg_metrics.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['leg','series','start_sim_s','end_sim_s','distance_m','longitudinal_m',
                         'lateral_m','heading_change_deg','position_error_m','heading_error_deg'])
        writer.writerows(results)
    for row in results:
        print(row[0], row[1], *(round(x, 4) for x in row[4:]), flush=True)
    return results

rclpy.init()
node = rclpy.create_node('step02_encoder_trial', parameter_overrides=[Parameter('use_sim_time', value=True)])
buffer = Buffer(node=node)
listener = TransformListener(buffer, node)
ns = '/robot1/'
for name, topic in [('ground_truth','odom'), ('wheel_odom','wheel/odom'),
                    ('filtered','odometry/filtered'), ('amcl_pose','amcl_pose')]:
    node.create_subscription(PoseWithCovarianceStamped if name == 'amcl_pose' else Odometry,
                             ns+topic, lambda msg, name=name: pose(name, msg), qos_profile_sensor_data)
node.create_subscription(OccupancyGrid,ns+'map',lambda m:static_map.update(grid=m),
                         QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(LaserScan, ns+'scan', update_scan, qos_profile_sensor_data)
node.create_subscription(Imu, ns+'imu', lambda msg: touch('imu',msg), qos_profile_sensor_data)
node.create_subscription(JointState, ns+'wheel_states', lambda msg: touch('wheel_states',msg), qos_profile_sensor_data)
node.create_subscription(Twist, ns+'cmd_vel', command, qos_profile_sensor_data)
for name in ('cmd_vel_smoothed','cmd_vel_monitored'):
    node.create_subscription(Twist, ns+name, lambda msg, key=name: monitored.append(
        (phase,now(),key,msg.linear.x,msg.linear.y,msg.angular.z)), qos_profile_sensor_data)
node.create_subscription(NavPath, ns+'plan', record_plan, qos_profile_sensor_data)
no_motion = node.create_client(Empty, ns+'request_nomotion_update')
client = ActionClient(node, MoveTo, ns+'move_to')
planner = ActionClient(node, ComputePathToPose, ns+'compute_path_to_pose')
def preflight_scan():
    spec=importlib.util.spec_from_file_location('scan_refinement','robotics/repair_navigation/repair_navigation/scan_refinement.py')
    implementation=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(implementation)
    if len(scans)<4 or 'grid' not in static_map:
        raise RuntimeError('No static map or synchronized scan')
    msg=scans[-4]
    when=Time.from_msg(msg.header.stamp)
    t=buffer.lookup_transform('map','base_link',when).transform
    mount=buffer.lookup_transform('base_link',msg.header.frame_id,Time()).transform
    seed=np.array([t.translation.x,t.translation.y,yaw(t.rotation)])
    fitted=implementation.ScanRefinement(static_map['grid']).fit(
        msg,seed,np.array([mount.translation.x,mount.translation.y,yaw(mount.rotation)]))
    if np.linalg.norm(fitted[:2]-seed[:2])>.12 or abs(compare.wrap_angle(fitted[2]-seed[2]))>.075:
        raise RuntimeError('Map pose and scan disagree at the start')

active = None
error = None
try:
    if not client.wait_for_server(timeout_sec=5) or not no_motion.wait_for_service(timeout_sec=5) or not planner.wait_for_server(timeout_sec=5):
        raise RuntimeError('MoveTo, Nav2 planner, or AMCL service unavailable')
    for _ in range(4):
        no_motion.call_async(Empty.Request())
        end = time.monotonic() + 0.45
        while time.monotonic() < end:
            spin()
    if not all(series.values()):
        raise RuntimeError(f'missing live series: {[name for name,v in series.items() if not v]}')
    map_deadline = time.monotonic() + 8
    while True:
        try:
            initial = map_pose()
            break
        except (RuntimeError, TransformException):
            if time.monotonic() >= map_deadline:
                raise
            spin()
    print(f'Start map pose: {initial}', flush=True)
    ready(3)
    settled(5)
    for leg_name,key in [(os.environ.get('DRIVE_PHASE','outbound'),os.environ.get('DRIVE_TARGET','lift_1_wait'))]:
        target=locations[key]
        for attempt in (0,):
            phase=leg_name if attempt==0 else leg_name+'_assisted'
            plan_to(target)
            start=settled(5)
            departure=time.monotonic()
            safety_snapshot()
            if fault:=new_gate_fault():
                raise RuntimeError(fault)
            goal=MoveTo.Goal(x=target['x'],y=target['y'],yaw=target['yaw'])
            terminal_offset=log.stat().st_size
            print(f'{phase}: MoveTo {key} ({goal.x:.3f}, {goal.y:.3f}, {goal.yaw:.3f})',flush=True)
            future=client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node,future,timeout_sec=5)
            if not future.done() or not future.result().accepted:
                raise RuntimeError('MoveTo goal rejected or acknowledgement timed out')
            active=future.result()
            result=active.get_result_async()
            limit=time.monotonic()+250
            last_sample=0.0
            while not result.done():
                spin()
                if time.monotonic()>limit:
                    raise RuntimeError('MoveTo exceeded the wall-time deadline')
                if time.monotonic()-last_sample>=.10:
                    safety_snapshot()
                    last_sample=time.monotonic()
                if fault:=new_gate_fault():
                    raise RuntimeError(fault)
            active=None
            arrived=time.monotonic()
            result_sim=now()
            outcome=result.result().status
            settled(6)
            hold_deadline=time.monotonic()+4
            while now()<result_sim+1.20:
                if time.monotonic()>hold_deadline:
                    raise RuntimeError('clock stopped during precision hold confirmation')
                spin()
            end=now()
            with log.open() as file:
                file.seek(terminal_offset)
                terminal=file.read()
            runs.append(dict(leg=phase,target=key,start_sim_s=start,end_sim_s=end,
                             action_wall_s=arrived-departure,status=outcome,
                             target_pose=[goal.x,goal.y,goal.yaw],result_sim_s=result_sim,
                             terminal_log=terminal.strip(),assisted=bool(attempt)))
            legs.append((phase,start,end))
            print(f'{phase} status {outcome}, wall {arrived-departure:.2f} s',flush=True)
            if outcome==GoalStatus.STATUS_SUCCEEDED:
                ready(1)
                break
            matched=any(text in terminal for text in (
                'Too few scan-to-map correspondences','LiDAR registration rejected',
                'Pose is outside the terminal correction envelope'))
            if attempt or not matched or new_gate_fault():
                raise RuntimeError(f'{phase}: action failure outside the approved localization fallback')
            p=map_pose()
            if math.hypot(p[0]-goal.x,p[1]-goal.y)>.35:
                raise RuntimeError(f'{phase}: terminal failure outside endpoint neighborhood')
            raise RuntimeError("Stopped near goal; separate LiDAR realignment eligible")
except (RuntimeError, TransformException) as exc:
    error = str(exc)
    print(f'FAIL: {error}', flush=True)
    if active is not None:
        cancellation = active.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancellation, timeout_sec=4)
        try:
            stopped_at = settled(6)
            legs.append((phase + '_partial', start, stopped_at))
            runs.append(dict(leg=phase+'_partial',target=key,start_sim_s=start,end_sim_s=stopped_at,
                             action_wall_s=time.monotonic()-departure,status='cancel_requested',
                             target_pose=[goal.x,goal.y,goal.yaw]))
            print('Standstill confirmed after cancel', flush=True)
        except RuntimeError as stop_error:
            print(stop_error, flush=True)
finally:
    if no_motion.service_is_ready():
        no_motion.call_async(Empty.Request())
    end = time.monotonic() + 1
    while time.monotonic() < end:
        spin()
    with (run/'raw_poses.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['series','stamp_s','x_m','y_m','yaw_rad'])
        for name, samples in series.items():
            writer.writerows((name, *row) for row in samples)
    with (run/'speeds.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['leg','series','stamp_sim_s','vx_mps','vy_mps','speed_mps','wz_radps'])
        writer.writerows(rows)
    results = endpoint_metrics()
    node.destroy_node()
    rclpy.shutdown()

def write_csv(name, fields, values):
    with (run/name).open('w',newline='') as file:
        writer=csv.writer(file)
        writer.writerow(fields)
        writer.writerows(values)

if matcher is not None:
    np.savez_compressed(run/'scan_registration_samples.npz', field=matcher.field,
                        origin=matcher.origin, resolution=matcher.resolution, **scan_snapshots)
write_csv('scan_timing.csv',['stamp_sim_s','map_tf_age_s','points','coverage_8cm','coverage_14cm'],scan_rows)
write_csv('planned_paths.csv',['leg','stamp_sim_s','index','x_map_m','y_map_m','yaw_rad'],planned)
write_csv('sensor_health.csv',['leg','stamp_sim_s','imu_age_s','wheel_age_s','ekf_age_s','scan_age_s','scan_points_in_stop_polygon','nearest_lidar_m'],health_rows)
write_csv('velocity_safety_chain.csv',['leg','stamp_sim_s','topic','vx_mps','vy_mps','wz_radps'],monitored)
write_csv('ekf_map_tf.csv',['stamp_sim_s','x_map_m','y_map_m','yaw_rad'],estimates)

def err(p,q):
    return math.hypot(p[0]-q[0],p[1]-q[1]),math.degrees(compare.wrap_angle(p[2]-q[2]))

def gt_map(p):
    return compare.align_pose(p,(0,0,0),spawn)

gt=compare.normalize_samples(series['ground_truth'])
amcl=compare.normalize_samples(series['amcl_pose'])
ekf_map=compare.normalize_samples(estimates)
ekf_odom=compare.normalize_samples(series['filtered'])
common_rows=[]
for name,src in [('amcl',amcl),('ekf_map_tf',ekf_map)]:
    for t,x,y,h in src:
        ref=compare.interpolate_pose(gt,t)
        if ref is not None:
            p=gt_map(ref)
            ep,ey=err((x,y,h),p)
            common_rows.append((name,t,*p,x,y,h,ep,ey))
write_csv('map_aligned.csv',['series','stamp_sim_s','gt_x_map_m','gt_y_map_m','gt_yaw_rad',
                         'estimate_x_map_m','estimate_y_map_m','estimate_yaw_rad',
                         'position_error_m','yaw_error_deg'],common_rows)
for leg in runs:
    start,end=leg['start_sim_s'],leg['end_sim_s']
    path=[row for row in gt if start<=row[0]<=end]
    leg['gt_samples']=len(path)
    leg['sim_s']=end-start
    leg['gt_path_m']=sum(math.hypot(a[1]-b[1],a[2]-b[2]) for a,b in zip(path,path[1:]))
    if path:
        leg['gt_stop_pose_map']=gt_map(path[-1][1:])
        leg['gt_stop_error_m'],leg['gt_stop_yaw_error_deg']=err(leg['gt_stop_pose_map'],leg['target_pose'])
    if 'result_sim_s' in leg:
        hold_start=leg['result_sim_s']+.10
        hold_end=hold_start+1
        interior = [row for row in gt if hold_start < row[0] < hold_end]
        edges = [compare.interpolate_pose(gt, t) for t in (hold_start, hold_end)]
        hold = ([(hold_start,*edges[0]), *interior, (hold_end,*edges[1])]
                if all(edge is not None for edge in edges) else [])
        if len(hold)>=25 and max(b[0]-a[0] for a,b in zip(hold,hold[1:]))<=.05:
            pose_errors=[err(gt_map(p[1:]),leg['target_pose']) for p in hold]
            leg['hold_gt_samples']=len(hold)
            leg['hold_gt_position_max_m']=max(x[0] for x in pose_errors)
            leg['hold_gt_yaw_max_deg']=max(abs(x[1]) for x in pose_errors)
            origin=hold[0][1:]
            leg['hold_gt_drift_max_m']=max(err(p[1:],origin)[0] for p in hold)
            leg['hold_gt_drift_max_deg']=max(abs(err(p[1:],origin)[1]) for p in hold)
            hold_speed=[row for row in rows if row[1]=='ground_truth' and hold_start<=row[2]<=hold_end]
            leg['hold_gt_speed_max_mps']=max(row[5] for row in hold_speed)
            leg['hold_gt_turn_max_radps']=max(abs(row[6]) for row in hold_speed)
            leg['precision_pass']=bool(leg['hold_gt_position_max_m']<=.10 and
                 leg['hold_gt_yaw_max_deg']<=3 and leg['hold_gt_speed_max_mps']<=.03 and
                 leg['hold_gt_turn_max_radps']<=.06)
    leg['stop_polygon_hit_samples']=sum(row[0]==leg['leg'].removesuffix('_partial') and row[-2]>=3 and start<=row[1]<=end for row in health_rows)
    if (p:=compare.interpolate_pose(ekf_map,end)) is not None:
        leg['tf_stop_error_m'],leg['tf_stop_yaw_error_deg']=err(p,leg['target_pose'])
    for name in ('amcl','ekf_map_tf'):
        metrics=[row[-2:] for row in common_rows if row[0]==name and start<=row[1]<=end]
        if metrics:
            leg[name+'_samples']=len(metrics)
            leg[name+'_rmse_m']=math.sqrt(sum(p*p for p,_ in metrics)/len(metrics))
            leg[name+'_yaw_rmse_deg']=math.sqrt(sum(h*h for _,h in metrics)/len(metrics))
            leg[name+'_median_m']=sorted(p for p,_ in metrics)[len(metrics)//2]
            leg[name+'_over_0p2_fraction']=sum(p>0.2 for p,_ in metrics)/len(metrics)
    start_gt,start_ekf=compare.interpolate_pose(gt,start),compare.interpolate_pose(ekf_odom,start)
    if start_gt is not None and start_ekf is not None:
        values=[]
        for t,x,y,h in ekf_odom:
            if start<=t<=end and (reference:=compare.interpolate_pose(gt,t)) is not None:
                values.append(err(compare.align_pose((x,y,h),start_ekf,start_gt),reference))
        if values:
            leg['ekf_relative_drift_rmse_m']=math.sqrt(sum(p*p for p,_ in values)/len(values))
            leg['ekf_relative_yaw_rmse_deg']=math.sqrt(sum(h*h for _,h in values)/len(values))
    print(json.dumps(leg),flush=True)
completed=[leg for leg in runs if leg['status']==GoalStatus.STATUS_SUCCEEDED]
if not error and (len(completed)!=1 or any(not leg.get('precision_pass') for leg in completed)):
    error='GT did not confirm 10 cm / 3 degree standstill at the stop'
(run/'precision_summary.json').write_text(json.dumps({'start_map':initial if 'initial' in globals() else None,
                'gt_map_anchor_from_scene_spawn':spawn,'legs':runs,'separate_lidar_realignments':alignments,'error':error},indent=2))
print(f'STEP 08 {"FAIL: " + error if error else "PASS"}',flush=True)
raise SystemExit(bool(error))
