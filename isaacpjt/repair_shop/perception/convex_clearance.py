"""Convex-collider clearance for continuous-IK path samples."""

from itertools import combinations, product

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
from scipy.spatial import ConvexHull


def _closest_simplex(points):
    """Closest point to the origin on the current Minkowski simplex."""
    best_distance = np.inf
    for size in range(1, min(4, len(points)) + 1):
        for indices in combinations(range(len(points)), size):
            face = points[list(indices)]
            if size == 1:
                weights = np.ones(1)
            else:
                edges = (face[1:] - face[0]).T
                others = np.linalg.lstsq(edges, -face[0], rcond=None)[0]
                weights = np.r_[1 - others.sum(), others]
                if weights.min() < -1e-10:
                    continue
            closest = weights @ face
            distance = closest @ closest
            if distance < best_distance:
                keep = points[np.asarray(indices)[weights > 1e-10]]
                best_distance, best = distance, (keep, closest)
    return best


def convex_distance(a, b, limit, tolerance=1e-6):
    """GJK distance capped once proven above limit. On uncertain convergence, reject."""
    d = a[0] - b[0]
    simplex = np.array([d])
    for _ in range(32):
        upper = np.linalg.norm(d)
        if upper <= tolerance:
            return 0.0
        n = d / upper
        w = a[np.argmin(a @ n)] - b[np.argmax(b @ n)]
        lower = float(w @ n)
        if upper - lower <= tolerance:
            return max(0.0, lower)
        if lower > limit:
            return lower
        simplex, d = _closest_simplex(np.vstack([simplex, w]))
    return 0.0


def _mesh_points(prim):
    if prim.IsA(UsdGeom.Mesh):
        return np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=float)
    if prim.IsA(UsdGeom.Cube):
        half = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
        return half * np.array(list(product((-1.0, 1.0), repeat=3)))
    return np.empty((0, 3))


def _hull(points):
    points = np.unique(points, axis=0)
    return points[ConvexHull(points).vertices]


def _shapes_in_frame(prim, frame, cache):
    shapes = {}
    inv = cache.GetLocalToWorldTransform(frame).GetInverse()
    for shape in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
        api = UsdPhysics.CollisionAPI(shape)
        if not api or not api.GetCollisionEnabledAttr().Get():
            continue
        points = []
        for geom in Usd.PrimRange(shape, Usd.TraverseInstanceProxies()):
            local = _mesh_points(geom)
            if len(local):
                rel = np.asarray(cache.GetLocalToWorldTransform(geom) * inv)
                points.append(local @ rel[:3, :3] + rel[3, :3])
        if points:
            shapes[str(shape.GetPath())] = _hull(np.vstack(points))
    return shapes


class WristClearance:
    """Collider-based check of the tool against all compatible UR links.

    Flange-to-adapter interfaces are fixed. Camera and bracket use their full
    oriented colliders. Multiple finger poses can be accumulated during a sweep.
    """

    ARM = ('base_link_inertia', 'shoulder_link', 'upper_arm_link', 'forearm_link',
           'wrist_1_link', 'wrist_2_link', 'wrist_3_link')

    def __init__(self, stage, robot_path):
        self.stage = stage
        self.robot = stage.GetPrimAtPath(robot_path)
        self.tool0 = stage.GetPrimAtPath(f'{robot_path}/ur_tool0')
        cache = UsdGeom.XformCache()
        self.arm = {}
        for link in self.ARM:
            body = stage.GetPrimAtPath(f'{robot_path}/ur_{link}')
            shapes = _shapes_in_frame(body, body, cache)
            if not shapes:
                raise ValueError(f'No arm collision geometry for {body.GetPath()}')
            self.arm[link] = shapes
        self.tool = {}
        self.add_tool_pose()

    def add_tool_pose(self):
        cache = UsdGeom.XformCache()
        for p in self.robot.GetChildren():
            name = p.GetName()
            if not name.startswith(('gripper_', 'd455_')) and name != 'ur_wrist_3_link':
                continue
            for path, points in _shapes_in_frame(p, self.tool0, cache).items():
                if path in self.tool:
                    points = _hull(np.vstack((self.tool[path], points)))
                self.tool[path] = points
        if not any('GraspHousingCollision' in name for name in self.tool):
            raise ValueError('The camera housing has no collision geometry')

    def clearance_q(self, ik, q, limit):
        tp, tr = ik.compute_forward_kinematics('tool0', q)
        tool = {n: pts @ tr.T + tp for n, pts in self.tool.items()}
        tool_bounds = {n: (p.min(axis=0), p.max(axis=0)) for n, p in tool.items()}
        best, nearest = np.inf, None
        for link, shapes in self.arm.items():
            # wrist_3 and the tool are rigidly joined; their physical contact
            # pairs are still checked by PhysX except the mounting flange itself.
            if link == 'wrist_3_link':
                continue
            lp, lr = ik.compute_forward_kinematics(link, q)
            for arm_path, vertices in shapes.items():
                arm = vertices @ lr.T + lp
                lo, hi = arm.min(axis=0), arm.max(axis=0)
                for tool_path, points in tool.items():
                    if link == 'wrist_2_link' and '/ur_wrist_3_link/' in tool_path:
                        continue
                    low, high = tool_bounds[tool_path]
                    lower = np.linalg.norm(np.maximum(np.maximum(lo - high, low - hi), 0))
                    distance = lower if lower > limit else convex_distance(arm, points, limit)
                    if distance < best:
                        best = distance
                        nearest = (arm_path, tool_path)
                    if best <= 0.0:
                        return best, nearest
        return best, nearest
