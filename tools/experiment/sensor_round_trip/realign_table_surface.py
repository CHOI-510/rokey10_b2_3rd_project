"""Stationary laser/map initialization for the robot1 validation run."""
import importlib.util
import json
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from nav2_msgs.srv import SetInitialPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import map_coordinates
from scipy.optimize import least_squares
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

spec = importlib.util.spec_from_file_location(
    'scan_refinement', 'robotics/repair_navigation/repair_navigation/scan_refinement.py')
scan_refinement = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scan_refinement)

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def scan_points(scan,mount):
    ranges=np.asarray(scan.ranges)
    direction=scan.angle_min+scan.angle_increment*np.arange(len(ranges))
    good=np.isfinite(ranges)&(ranges>.35)&(ranges<scan.range_max-.15)
    p=ranges[good,None]*np.column_stack((np.cos(direction[good]),np.sin(direction[good])))
    return p@scan_refinement.rotation(mount[2]).T+mount[:2]

def fit_scan(matcher,points,seed):
    def distances(p, pts):
        xy=pts@scan_refinement.rotation(p[2]).T+p[:2]
        ij=(xy-matcher.origin)/matcher.resolution-.5
        return map_coordinates(matcher.field,ij[:,::-1].T,order=1,mode='constant',cval=.75)

    def score(p,pts):
        return float(np.minimum(np.abs(distances(p,pts)),.35).mean())

    coarse=points[::3]
    grid=[]
    for theta in np.arange(-math.pi,math.pi,.10):
        for x in np.arange(-1.8,1.801,.18):
            for y in np.arange(-1.8,1.801,.18):
                p=seed+[x,y,theta]
                grid.append((score(p,coarse),p))
    grid.sort(key=lambda v:v[0])
    seeds=[]
    for _,p in grid:
        if all(np.linalg.norm(p[:2]-q[:2])>.12 or abs(math.remainder(p[2]-q[2],math.tau))>.06 for q in seeds):
            seeds.append(p)
            if len(seeds)==24:
                break
    solutions=[]
    for p in seeds:
        selected=np.abs(distances(p,points))<.23
        if np.count_nonzero(selected)<60:
            continue
        fit=least_squares(lambda q:distances(q,points[selected]),p,loss='soft_l1',
                          f_scale=.045,max_nfev=48)
        if fit.success:
            width=max(np.median(np.linalg.norm(points[selected],axis=1)),1.)
            sv=np.linalg.svd(fit.jac*[1.,1.,1./width],compute_uv=False)
            solutions.append((score(fit.x,points),fit.x,float(sv[-1]/sv[0])))
    if not solutions:
        raise RuntimeError('No plausible laser-to-map alignment')
    solutions.sort(key=lambda v:v[0])
    cost,pose,condition=solutions[0]
    alternative=next((v[0] for v in solutions
                      if np.linalg.norm(v[1][:2]-pose[:2])>.12 or abs(math.remainder(v[1][2]-pose[2],math.tau))>.07),None)
    residual=np.abs(distances(pose,points))
    coverage=float(np.mean(residual<.08))
    if (coverage<.65 or np.median(residual)>.05 or condition<.06 or
            (alternative is not None and alternative-cost<.025) or
            np.max(np.abs(pose[:2]-seed[:2]))>1.8):
        raise RuntimeError(f'Laser alignment rejected: coverage {coverage:.3f}, cost {cost:.3f}, '
                           f'condition {condition:.3f}, alternate {alternative}, seed {seed}, pose {pose}')
    return pose,dict(best_cost_m=cost,median_residual_m=float(np.median(residual)),coverage_8cm=coverage,
                     condition=condition,alternative_cost_m=alternative)

def main():
    rclpy.init()
    node=rclpy.create_node('step08_laser_initialization',parameter_overrides=[Parameter('use_sim_time',value=True)])
    buf=Buffer(node=node)
    listener=TransformListener(buf,node)
    state={}
    scans=[]
    def receive_scan(msg):
        scans.append(msg)
        del scans[:-12]
    def receive_odom(msg):
        v=msg.twist.twist
        p=msg.pose.pose
        state['odom']=(time.monotonic(),math.hypot(v.linear.x,v.linear.y),abs(v.angular.z),
                       np.array([p.position.x,p.position.y,yaw(p.orientation)]))
    node.create_subscription(LaserScan,'/robot1/scan',receive_scan,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/robot1/odometry/filtered',receive_odom,qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,'/robot1/map',lambda msg:state.update(grid=msg),
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def collect(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.035)
    def tf(target,source,stamp):
        t=buf.lookup_transform(target,source,stamp).transform
        return np.array([t.translation.x,t.translation.y,yaw(t.rotation)])
    def stopped():
        when,speed,turn,pose=state['odom']
        if time.monotonic()-when>.35 or speed>.02 or turn>.04:
            raise RuntimeError('Robot must be stopped for laser initialization')
        return pose
    try:
        collect(2.5)
        stationary=stopped()
        matcher=scan_refinement.ScanRefinement(state['grid'],(-4.097,-11.083,7.463,-9.151))
        if len(scans)<8:
            raise RuntimeError('Insufficient live scans')
        snapshots = list(scans)[-12::2]
        collect(.20)
        matches = []
        for scan in snapshots:
            tf('odom','base_link',Time.from_msg(scan.header.stamp))
            if os.environ.get('RELOCALIZATION_AMCL_SEED'):
                seed = np.asarray(json.loads(os.environ['RELOCALIZATION_AMCL_SEED']), dtype=float)
            else:
                seed = tf('map','base_link',Time.from_msg(scan.header.stamp))
            mount = tf('base_link',scan.header.frame_id,Time())
            try:
                fit = fit_scan(matcher,scan_points(scan,mount),seed)
            except RuntimeError as exc:
                print(f"Rejected scan: {exc}", flush=True)
            else:
                matches.append(fit)
                print(f"Accepted scan: {fit[1]}", flush=True)
        if len(matches) < 2:
            raise RuntimeError('Fewer than two independent stopped scans satisfy the original gates')
        reference = matches[-1][0]
        if any(np.linalg.norm(p[:2]-reference[:2])>.045 or
               abs(math.remainder(p[2]-reference[2],math.tau))>.035 for p,_ in matches):
            raise RuntimeError('Accepted stopped scans disagree')
        p,quality=matches[-1]
        p0,_=matches[0]
        if np.linalg.norm(p[:2]-p0[:2])>.045 or abs(math.remainder(p[2]-p0[2],math.tau))>.035:
            raise RuntimeError('Independent stopped scans disagree')
        collect(.3)
        after=stopped()
        if np.linalg.norm(after[:2]-stationary[:2])>.025 or abs(math.remainder(after[2]-stationary[2],math.tau))>.03:
            raise RuntimeError('Robot moved during the laser alignment')
        client=node.create_client(SetInitialPose,'/robot1/set_initial_pose')
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError('AMCL SetInitialPose service unavailable')
        request=SetInitialPose.Request()
        request.pose.header.frame_id='map'
        request.pose.header.stamp=node.get_clock().now().to_msg()
        q=request.pose.pose.pose
        q.position.x,q.position.y=map(float,p[:2])
        q.orientation.z,q.orientation.w=math.sin(p[2]/2),math.cos(p[2]/2)
        covariance=[0.0]*36
        covariance[0]=covariance[7]=.04**2
        covariance[35]=math.radians(2)**2
        request.pose.pose.covariance=covariance
        future=client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=3)
        if not future.done() or future.result() is None:
            raise RuntimeError('AMCL initial pose update was not acknowledged')
        collect(1.0)
        current=tf('map','base_link',Time())
        if np.linalg.norm(current[:2]-p[:2])>.18 or abs(math.remainder(current[2]-p[2],math.tau))>.10:
            raise RuntimeError('AMCL did not converge within the terminal-refinement capture range')
        report=dict(seed=seed.tolist(),lidar_pose=p.tolist(),amcl_after=current.tolist(),quality=quality,
                    independent_scan_position_delta_m=float(np.linalg.norm(p[:2]-p0[:2])),
                    independent_scan_heading_delta_deg=math.degrees(math.remainder(p[2]-p0[2],math.tau)))
        Path(os.environ['EXPERIMENT_RUN_DIR'],'relocalization.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
