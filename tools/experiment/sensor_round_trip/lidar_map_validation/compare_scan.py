"""Measure exact scan-stamp projections against occupied/free cell boundaries."""
import bisect
import json
from pathlib import Path
import sqlite3
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformException


def stamp(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def matrix(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def xyz(v):
    return np.array([v.x, v.y, v.z])


def apply(transform, points):
    return matrix(transform.rotation).apply(points) + xyz(transform.translation)


def boundary(grid, resolution):
    occupied = grid >= 65
    edges = []
    for axis in (0, 1):
        first = [slice(None), slice(None)]
        second = first[:]
        first[axis], second[axis] = slice(None, -1), slice(1, None)
        a, b = tuple(first), tuple(second)
        interface = (occupied[a] & (grid[b] == 0)) | (occupied[b] & (grid[a] == 0))
        centers = np.argwhere(interface).astype(float) + 0.5
        centers[:, axis] += 0.5
        direction = np.eye(2)[axis] * 0.0
        direction[1 - axis] = resolution / 2
        edges.extend((center[::-1], direction[::-1]) for center in centers * resolution)
    center, direction = np.array(edges).transpose(1, 0, 2)
    return center, direction


def nearest(points, centers, half_edges, tree):
    _, neighbors = tree.query(points, k=8)
    delta = points[:, None] - centers[neighbors]
    half = half_edges[neighbors]
    projection = ((delta * half).sum(axis=2) / (half * half).sum(axis=2)).clip(-1, 1)
    residual = delta - projection[..., None] * half
    distance = np.linalg.norm(residual, axis=2)
    selected = distance.argmin(axis=1)
    return residual[np.arange(len(points)), selected]


def summary(points, residual):
    if not len(points):
        return {"points": 0}
    distance = np.linalg.norm(residual, axis=1)
    return {
        "points": len(points),
        "within_8cm_ratio": float(np.mean(distance <= .08)),
        "median_m": float(np.median(distance)),
        "median_dx_dy_m": np.median(residual, axis=0).tolist(),
        "median_xy_m": np.median(points, axis=0).tolist(),
        "p95_m": float(np.quantile(distance, .95)),
    }


def main():
    run = Path(sys.argv[1])
    database = next((run / "bag").glob("*.db3"))
    db = sqlite3.connect(f"file:{database}?mode=ro", uri=True)
    rows = db.execute("select name,type,data from messages join topics on topics.id=messages.topic_id order by timestamp")
    tf = Buffer(cache_time=Duration(seconds=3600))
    samples, ground_truth, grid = [], {}, None
    types = {}
    for name, type_name, data in rows:
        if name not in ("/robot1/tf", "/robot1/tf_static", "/robot1/scan", "/robot1/map", "/robot1/sim_gt_pose"):
            continue
        if type_name not in types:
            types[type_name] = get_message(type_name)
        msg = deserialize_message(data, types[type_name])
        if name.endswith("/tf_static"):
            for item in msg.transforms:
                tf.set_transform_static(item, "bag")
        elif name.endswith("/tf"):
            for item in msg.transforms:
                tf.set_transform(item, "bag")
        elif name.endswith("/scan"):
            samples.append(msg)
        elif name.endswith("/map"):
            grid = msg
        elif msg.header.frame_id == "map" and stamp(msg.header):
            ground_truth[stamp(msg.header)] = msg.pose

    if grid is None:
        raise RuntimeError("OccupancyGrid was not recorded")
    gt_times = sorted(ground_truth)
    pixels = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
    resolution = grid.info.resolution
    centers, edges = boundary(pixels, resolution)
    tree = cKDTree(centers)
    origin = xyz(grid.info.origin.position)
    rotation = matrix(grid.info.origin.orientation)
    clouds = {"AMCL": [], "GT": []}
    errors = {"missing_tf": 0, "missing_gt_bracket": 0, "noninstant_scan": 0}
    used_stamps = []
    poses = []
    for scan in samples:
        if scan.time_increment:
            errors["noninstant_scan"] += 1
            continue
        when = stamp(scan.header)
        idx = bisect.bisect_left(gt_times, when)
        if idx == 0 or idx == len(gt_times) or gt_times[idx] - gt_times[idx - 1] > 200_000_000:
            errors["missing_gt_bracket"] += 1
            continue
        try:
            instant = Time(nanoseconds=when)
            map_laser = tf.lookup_transform(grid.header.frame_id, scan.header.frame_id, instant)
            map_base = tf.lookup_transform(grid.header.frame_id, "base_link", instant)
            base_laser = tf.lookup_transform("base_link", scan.header.frame_id, instant)
        except TransformException:
            errors["missing_tf"] += 1
            continue
        angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        ranges = np.asarray(scan.ranges, dtype=float)
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < scan.range_max)
        points = np.column_stack((ranges[valid] * np.cos(angles[valid]),
                                  ranges[valid] * np.sin(angles[valid]), np.zeros(valid.sum())))
        left, right = gt_times[idx - 1:idx + 1]
        a, b = ground_truth[left], ground_truth[right]
        weight = (when - left) / (right - left)
        pos = (1 - weight) * xyz(a.position) + weight * xyz(b.position)
        orientation = Slerp([0, 1], Rotation.concatenate([matrix(a.orientation), matrix(b.orientation)]))([weight])[0]
        gt_points = orientation.apply(apply(base_laser.transform, points)) + pos
        clouds["AMCL"].append(apply(map_laser.transform, points))
        clouds["GT"].append(gt_points)
        amcl_pos = xyz(map_base.transform.translation)
        relative = orientation.inv() * matrix(map_base.transform.rotation)
        poses.append([*pos[:2], *amcl_pos[:2], relative.as_euler("xyz", degrees=True)[2]])
        used_stamps.append(when)
    if not used_stamps:
        raise RuntimeError(f"No paired scans: {errors}, scans={len(samples)}, GT={len(gt_times)}")

    report = {"scans_total": len(samples), "paired_scans": len(used_stamps), "dropped": errors,
              "resolution_m": resolution, "first_scan_ros_ns": used_stamps[0], "last_scan_ros_ns": used_stamps[-1]}
    report["pose_medians_gt_x_y_amcl_x_y_yaw_difference_deg"] = np.median(poses, axis=0).tolist()
    if gt_times:
        gt_pos = np.array([xyz(ground_truth[t].position) for t in gt_times])
        report["gt_xy_span_m"] = np.ptp(gt_pos[:, :2], axis=0).tolist()

    # Regions use latest authored structural bounds with a small margin. They are
    # spatial samples, not proof of a given return's object identity.
    regions = {
        "west_wall": [-10.45, -9.3, -9.75, 10.4],
        "north_wall": [-10.45, 9.75, 18.45, 10.45],
        "south_wall": [-10.45, -9.45, 18.45, -8.75],
        "east_wall": [17.75, -9.3, 18.45, 10.3],
        "toolboxes_at_scan_height_candidate": [3.82, -8.72, 7.55, -8.08],
        "station_1_post_0": [-4.10, 6.12, -3.50, 6.88],
        "station_1_post_1": [-.50, 6.12, .10, 6.88],
        "station_2_post_0": [6.90, 6.12, 7.50, 6.88],
        "station_2_post_1": [10.50, 6.12, 11.10, 6.88],
        "tool_table": [0.95, -9.25, 10.4, -7.55],
        "parts_rack": [10.05, -9.25, 14.55, -8.30],
        "warehouse_shelving": [-10.20, -0.10, -9.23, 10.10],
        "service_tray_1": [.65, 4.95, 2.35, 6.25],
        "service_tray_2": [11.65, 4.95, 13.35, 6.25],
        "charging_area": [-9.25, -6.85, 0.05, -5.15],
    }
    fig, axes = plt.subplots(1, 2, figsize=(16, 8), layout="constrained")
    ref = rotation.apply(np.column_stack((centers, np.zeros(len(centers))))) + origin
    gx, gy = np.concatenate(clouds["GT"])[:, :2].T
    for ax, (mode, series) in zip(axes, clouds.items()):
        world = np.concatenate(series)
        local = rotation.inv().apply(world - origin)[:, :2]
        residual = nearest(local, centers, edges, tree)
        residual_world = rotation.apply(np.column_stack((residual, np.zeros(len(residual)))))[:, :2]
        x, y = world[:, :2].T
        report[mode] = {"all": summary(world[:, :2], residual_world), "regions": {}}
        for name, (x0, y0, x1, y1) in regions.items():
            mask = (x0 <= gx) & (gx <= x1) & (y0 <= gy) & (gy <= y1)
            report[mode]["regions"][name] = summary(world[mask, :2], residual_world[mask])
        np.savetxt(run / f"points_{mode}.csv", np.column_stack((world[:, :2], residual_world)),
                   delimiter=",", header="x_m,y_m,dx_from_map_m,dy_from_map_m", comments="")
        ax.scatter(ref[:, 0], ref[:, 1], s=1, c="black", label="Map occupied/free boundary")
        dots = ax.scatter(x, y, s=4, c=np.linalg.norm(residual, axis=1), vmin=0, vmax=.5, cmap="plasma")
        ax.set(title=mode, xlabel="map X (m)", ylabel="map Y (m)", aspect="equal")
        ax.legend(loc="lower right")
    fig.colorbar(dots, ax=axes, label="Distance to nearest map boundary (m, clipped at 0.5)")
    fig.savefig(run / "lidar_map_overlay.png", dpi=180)
    (run / "metrics.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
