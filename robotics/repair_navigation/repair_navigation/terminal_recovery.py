
import math
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.ndimage import map_coordinates
from scipy.optimize import least_squares
from nav2_msgs.srv import SetInitialPose
from rclpy.time import Time
from tf2_ros import TransformException

from repair_common.config_loader import load_timing
from . import scan_refinement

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


class TerminalRecovery:
    def __init__(self, node, alignment, group):
        self.node = node
        self.a = alignment
        self.client = node.create_client(
            SetInitialPose, "set_initial_pose",
            callback_group=group
        )

    def run(self, goal, check):
        a = self.a
        node = self.node
        freshness = load_timing().get("sensor_freshness_s", {})
        wall_age_s = max(0.35, float(freshness.get("wall_age_s", 0.35)))
        sim_age_ns = int(max(0.35, float(freshness.get("scan_age_s", 0.35))) * 1_000_000_000)

        a.wait_until_stopped(goal, check)
        baseline = np.asarray(a.odom[3])

        def guard():
            a.stop()
            if goal.is_cancel_requested:
                raise RuntimeError("Recovery canceled")
            if check:
                check()

            sample = a.odom
            if sample is None:
                raise RuntimeError("Recovery odometry missing")

            received, stamp, motion, pose = sample
            now = node.get_clock().now().nanoseconds

            if (
                time.monotonic()-received > wall_age_s
                or abs(now-stamp) > sim_age_ns
                or not np.isfinite(pose).all()
                or math.hypot(
                    motion.linear.x,
                    motion.linear.y
                ) > .02
                or abs(motion.angular.z) > .04
                or np.linalg.norm(
                    np.asarray(pose[:2])-baseline[:2]
                ) > .025
                or abs(math.remainder(
                    pose[2]-baseline[2], math.tau
                )) > .03
            ):
                raise RuntimeError(
                    "Recovery stationary condition failed"
                )

        def tf(target, source, stamp):
            t = a.buffer.lookup_transform(
                target, source, stamp
            ).transform

            q = t.rotation

            p = np.array([
                t.translation.x,
                t.translation.y,
                math.atan2(
                    2*(q.w*q.z+q.x*q.y),
                    1-2*(q.y*q.y+q.z*q.z)
                )
            ])

            if not np.isfinite(p).all():
                raise RuntimeError("Invalid recovery TF")

            return p

        matcher = a.refiner

        if matcher is None:
            raise RuntimeError("Recovery map missing")

        last = node.get_clock().now().nanoseconds
        deadline = time.monotonic()+max(15.0, wall_age_s * 12.0)
        snapshots = []

        while len(snapshots) < 6:
            guard()

            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Recovery scan synchronization timeout"
                )

            now = node.get_clock().now().nanoseconds

            for received, scan in a.scans.copy():
                stamp = Time.from_msg(scan.header.stamp)
                ns = stamp.nanoseconds

                if (
                    ns-last < 150_000_000
                    or not 0 <= now-ns <= sim_age_ns
                    or time.monotonic()-received > wall_age_s
                ):
                    continue

                try:
                    tf("odom", "base_link", stamp)
                    seed = tf("map", "base_link", stamp)
                    mount = tf(
                        "base_link",
                        scan.header.frame_id,
                        stamp
                    )
                except TransformException:
                    continue

                snapshots.append((scan, seed, mount))
                last = ns

                node.get_logger().info(
                    f"Recovery synchronized {len(snapshots)}/6"
                )
                break

            time.sleep(.05)

        def match_all():
            matches = []

            for scan, seed, mount in snapshots:
                try:
                    points = scan_points(scan, mount)

                    if len(points) < 60:
                        continue

                    matches.append(
                        fit_scan(matcher, points, seed)
                    )

                except RuntimeError:
                    continue

            return matches

        def verify_live():
            guard()

            scans = a.scans.copy()

            if (
                a.refiner is not matcher
                or not scans
                or time.monotonic()-scans[-1][0] > wall_age_s
            ):
                raise RuntimeError(
                    "Recovery scan/map unavailable"
                )

        pool = ThreadPoolExecutor(max_workers=1)

        try:
            future = pool.submit(match_all)
            deadline = time.monotonic()+60

            while not future.done():
                verify_live()

                if time.monotonic() > deadline:
                    raise RuntimeError(
                        "Recovery matching timeout"
                    )

                time.sleep(.05)

            matches = future.result()

        finally:
            pool.shutdown(
                wait=False, cancel_futures=True
            )

        verify_live()

        if len(matches) < 2:
            raise RuntimeError(
                "Insufficient recovery matches"
            )

        pose, quality = matches[-1]

        for p, _ in matches:
            if (
                not np.isfinite(p).all()
                or np.linalg.norm(p[:2]-pose[:2]) > .045
                or abs(math.remainder(
                    p[2]-pose[2], math.tau
                )) > .035
            ):
                raise RuntimeError(
                    "Recovery scans disagree"
                )

        node.get_logger().info(
            f"Recovery accepted {len(matches)}/6: {quality}"
        )

        if not self.client.wait_for_service(timeout_sec=3):
            raise RuntimeError("AMCL service unavailable")

        verify_live()

        request = SetInitialPose.Request()
        request.pose.header.frame_id = "map"
        request.pose.header.stamp = (
            node.get_clock().now().to_msg()
        )

        p = request.pose.pose.pose
        p.position.x, p.position.y = map(float, pose[:2])
        p.orientation.z = math.sin(pose[2]/2)
        p.orientation.w = math.cos(pose[2]/2)

        covariance = [0.0]*36
        covariance[0] = covariance[7] = .04**2
        covariance[35] = math.radians(2)**2
        request.pose.pose.covariance = covariance

        future = self.client.call_async(request)
        deadline = time.monotonic()+5

        while not future.done():
            verify_live()

            if time.monotonic() > deadline:
                raise RuntimeError("AMCL update timeout")

            time.sleep(.05)

        if future.result() is None:
            raise RuntimeError("AMCL update failed")

        started = node.get_clock().now().nanoseconds
        deadline = time.monotonic()+max(8.0, wall_age_s * 6.0)

        while time.monotonic() < deadline:
            verify_live()

            try:
                current = tf("map", "base_link", Time())
            except TransformException:
                time.sleep(.05)
                continue

            if (
                node.get_clock().now().nanoseconds-started
                >= 1_000_000_000
                and np.linalg.norm(
                    current[:2]-pose[:2]
                ) <= .18
                and abs(math.remainder(
                    current[2]-pose[2], math.tau
                )) <= .10
            ):
                a.scan_solution = None

                node.get_logger().info(
                    "RECOVERY SUCCESS: retrying same goal"
                )
                return

            time.sleep(.05)

        raise RuntimeError("AMCL recovery did not converge")
