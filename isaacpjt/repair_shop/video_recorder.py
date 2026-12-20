"""Offscreen Isaac verification video recorder: aligned top-view + wall-safe smooth follow cams."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import time

import numpy as np


ROBOT_VIEW_LABELS = {
    'robot1': '투핑거1',
    'robot2': '투핑거2',
    'robot3': '흡착',
}
TOP_VIEW_LABEL = '탑뷰'

# Outer shop interior bounds inside ShopDesign walls (WallLeft=-10, Right=+18, Bottom=-9, Top=+7).
SHOP_INTERIOR = (-9.30, 17.30, -8.30, 6.30)
CAM_Z_BOUNDS = (1.55, 3.65)
TOP_VIEW_CFG = {
    'eye': (4.0, -1.0, 23.0),
    'target': (4.0, -1.0, 0.0),
    'up': (0.0, 1.0, 0.0),
    'hfov_deg': 71.0,
    'resolution': (960, 540),
}


def video_filename(index: str, description: str, view_label: str, ext: str = '.mp4') -> str:
    """Format '{인덱스번호}_{시나리오 간단 설명}_{탑뷰|투핑거1|투핑거2|흡착}.mp4' safely."""
    idx = str(index).strip()
    desc = str(description).strip().replace('/', '_').replace(' ', '_')
    return f'{idx}_{desc}_{view_label}{ext}'


def point_inside_shop(x: float, y: float, z: float, bounds=SHOP_INTERIOR, z_bounds=CAM_Z_BOUNDS) -> bool:
    return (bounds[0] <= x <= bounds[1]
            and bounds[2] <= y <= bounds[3]
            and z_bounds[0] <= z <= z_bounds[1])


def segment_hits_aabb(p0, p1, aabb, margin: float = 0.30) -> bool:
    """Return True if segment p0->p1 intersects expanded 3D AABB (xmin, ymin, zmin, xmax, ymax, zmax)."""
    x0, y0, z0 = p0
    x1, y1, z1 = p1
    bmin = (aabb[0] - margin, aabb[1] - margin, aabb[2] - margin)
    bmax = (aabb[3] + margin, aabb[4] + margin, aabb[5] + margin)
    tmin, tmax = 0.0, 1.0
    for s, e, lo, hi in zip((x0, y0, z0), (x1, y1, z1), bmin, bmax):
        d = e - s
        if abs(d) < 1e-8:
            if s < lo or s > hi:
                return False
        else:
            t1 = (lo - s) / d
            t2 = (hi - s) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def choose_safe_follow_eye(
    robot_xy_yaw,
    prev_eye,
    static_aabbs,
    raycast_ok_fn=None,
    *,
    bounds=SHOP_INTERIOR,
):
    """Select an elevated, smooth, wall-and-obstacle-free follow camera world position."""
    rx, ry, ryaw = float(robot_xy_yaw[0]), float(robot_xy_yaw[1]), float(robot_xy_yaw[2])
    target_anchor = (rx, ry, 0.95)
    pref_az = ryaw + math.pi + 0.35
    prev_az = (math.atan2(prev_eye[1] - ry, prev_eye[0] - rx)
               if prev_eye is not None and math.hypot(prev_eye[0] - rx, prev_eye[1] - ry) > 0.2
               else pref_az)

    def clear(cand):
        cx, cy, cz = cand
        if not point_inside_shop(cx, cy, cz, bounds=bounds):
            return False
        for box in static_aabbs:
            if segment_hits_aabb(target_anchor, cand, box, margin=0.32):
                return False
        if prev_eye is not None:
            # Never jump across an obstacle/wall from previous smoothed eye position.
            for box in static_aabbs:
                if segment_hits_aabb(prev_eye, cand, box, margin=0.22):
                    return False
        if raycast_ok_fn is not None and not raycast_ok_fn(target_anchor, cand):
            return False
        return True

    angle_offsets = [0, 20, -20, 40, -40, 65, -65, 90, -90, 120, -120, 150, -150, 180]
    radii_heights = [(2.45, 2.35), (2.05, 2.55), (1.65, 2.90), (1.30, 3.25)]
    best = None
    best_cost = float('inf')
    for dist_xy, z in radii_heights:
        for deg in angle_offsets:
            az = pref_az + math.radians(deg)
            cand = (rx + dist_xy * math.cos(az), ry + dist_xy * math.sin(az), z)
            if not clear(cand):
                continue
            d_prev = abs(math.atan2(math.sin(az - prev_az), math.cos(az - prev_az)))
            d_pref = abs(math.atan2(math.sin(az - pref_az), math.cos(az - pref_az)))
            cost = 0.65 * d_prev + 0.35 * d_pref + 0.15 * abs(dist_xy - 2.45)
            if cost < best_cost:
                best_cost = cost
                best = cand
        if best is not None:
            break
    if best is not None:
        return best
    # Guaranteed safe fallback clamped inside shop above robot.
    cx = min(max(rx, bounds[0]), bounds[1])
    cy = min(max(ry, bounds[2]), bounds[3])
    return (cx, cy, CAM_Z_BOUNDS[1])


def should_capture_frame(
    last_write_sim: float | None,
    sim_time: float,
    video_fps: float,
) -> tuple[bool, float]:
    """Sample frames strictly by simulation time so playback matches 1.0x real robot speed."""
    interval = 1.0 / max(1.0, float(video_fps))
    if last_write_sim is None or sim_time < last_write_sim:
        return True, float(sim_time)
    elapsed = sim_time - last_write_sim
    if elapsed < interval - 1e-6:
        return False, last_write_sim
    next_mark = float(sim_time) if elapsed >= 2.0 * interval else last_write_sim + interval
    return True, next_mark


def smooth_vec(prev, target, dt: float, tau: float = 0.45):
    if prev is None:
        return tuple(float(v) for v in target)
    alpha = 1.0 - math.exp(-max(0.0, dt) / max(0.05, tau))
    alpha = min(max(alpha, 0.05), 0.45)
    return tuple(prev[i] + alpha * (float(target[i]) - prev[i]) for i in range(len(target)))


class SimVideoRecorder:
    """Manages offscreen Isaac TopView & per-robot follow cameras controlled via /sim/record_cmd."""

    def __init__(self, world, cfg: dict, robot_names: list[str], *, video_fps: float = 15.0):
        import cv2
        import omni.physx
        import omni.replicator.core as rep
        import omni.usd
        import rclpy
        from pxr import Gf, Usd, UsdGeom
        from std_msgs.msg import String

        self._cv2 = cv2
        self._Gf = Gf
        self._UsdGeom = UsdGeom
        self._world = world
        self._video_fps = float(video_fps)
        self._robot_cfgs = {r['name']: r for r in cfg['robots'] if r['name'] in robot_names}
        self._stage = omni.usd.get_context().get_stage()
        self._physx_sq = omni.physx.get_physx_scene_query_interface()
        self._static_aabbs = self._collect_static_aabbs(Usd, UsdGeom)

        if not rclpy.ok():
            rclpy.init()
        self._node = rclpy.create_node('isaac_video_recorder')
        self._ack_pub = self._node.create_publisher(String, '/sim/record_ack', 10)
        self._pending_cmds = []
        self._node.create_subscription(String, '/sim/record_cmd', self._on_cmd, 10)

        self._cameras = {}  # key ('top_view' | robot_id) -> dict(path, rp, ann, res, eye, target, writer, tmp_path, final_path)
        self._init_camera('top_view', TOP_VIEW_CFG['resolution'], TOP_VIEW_CFG['hfov_deg'],
                          TOP_VIEW_CFG['eye'], TOP_VIEW_CFG['target'], TOP_VIEW_CFG['up'], rep, UsdGeom, Gf)
        for rid in robot_names:
            self._init_camera(rid, (640, 360), 72.0, (0.0, 0.0, 2.5), (0.0, 0.0, 0.7), (0.0, 0.0, 1.0),
                              rep, UsdGeom, Gf)

        self._active = None  # dict(id, index, label, robots, out_dir, active_keys, last_write)
        print(f'[video_recorder] initialized top_view + {list(self._robot_cfgs)} ({len(self._static_aabbs)} wall/obstacle AABBs)',
              flush=True)

    def _collect_static_aabbs(self, Usd, UsdGeom):
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        roots = ('/World/ShopDesign', '/World/LargeWarehouse', '/World/PartsRack', '/World/ToolRack')
        boxes = []
        for prim in self._stage.Traverse():
            path = str(prim.GetPath())
            if not any(path.startswith(r) for r in roots):
                continue
            if not (prim.IsA(UsdGeom.Cube) or prim.IsA(UsdGeom.Mesh)):
                continue
            name = prim.GetName().lower()
            if 'floor' in name or 'ground' in name:
                continue
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if rng.IsEmpty():
                continue
            mn, mx = rng.GetMin(), rng.GetMax()
            sx, sy, sz = mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]
            if sz < 1.15 or (sx > 20.0 and sy > 12.0):
                continue
            boxes.append((float(mn[0]), float(mn[1]), float(mn[2]), float(mx[0]), float(mx[1]), float(mx[2])))
        return boxes

    def _init_camera(self, key: str, res: tuple[int, int], hfov_deg: float, eye, target, up, rep, UsdGeom, Gf):
        path = f'/World/_RecCam_{key}'
        cam = UsdGeom.Camera.Define(self._stage, path)
        aperture = 20.955
        cam.CreateHorizontalApertureAttr(aperture)
        cam.CreateVerticalApertureAttr(aperture * res[1] / res[0])
        cam.CreateFocalLengthAttr(aperture / (2.0 * math.tan(math.radians(hfov_deg) / 2.0)))
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 120.0))
        xf = UsdGeom.Xformable(cam.GetPrim())
        op = xf.AddTransformOp()
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(*up)).GetInverse()
        op.Set(m)

        rp = rep.create.render_product(path, res)
        ann = rep.AnnotatorRegistry.get_annotator('rgb')
        ann.attach(rp)
        self._set_rp_enabled(rp, False)
        self._cameras[key] = {
            'path': path, 'xform_op': op, 'rp': rp, 'ann': ann, 'res': res,
            'eye': None, 'target': None, 'writer': None, 'tmp_path': None, 'final_path': None,
        }

    @staticmethod
    def _set_rp_enabled(rp, enabled: bool):
        try:
            rp.hydra_texture.set_updates_enabled(bool(enabled))
        except Exception:
            pass

    def _on_cmd(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict) and data.get('cmd'):
                self._pending_cmds.append(data)
        except Exception:
            pass

    def _publish_ack(self, payload: dict):
        from std_msgs.msg import String
        self._ack_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _raycast_ok(self, robot_id: str, p0, p1) -> bool:
        d = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2])
        dist = math.sqrt(sum(v * v for v in d))
        if dist < 0.05:
            return True
        dir_n = (d[0] / dist, d[1] / dist, d[2] / dist)
        blocked = False
        robot_prefix = f'/World/{robot_id}'

        def on_hit(hit):
            nonlocal blocked
            rb = str(getattr(hit, 'rigid_body', '') or '')
            col = str(getattr(hit, 'collision', '') or '')
            if rb.startswith(robot_prefix) or col.startswith(robot_prefix):
                return True
            if float(hit.distance) < dist - 0.12:
                blocked = True
                return False
            return True

        try:
            self._physx_sq.raycast_all(p0, dir_n, dist, on_hit)
        except Exception:
            return True
        return not blocked

    def _start_recording(self, cmd: dict):
        if self._active is not None:
            self._finish_recording(save=False)
        out_dir = Path(cmd['out_dir'])
        out_dir.mkdir(parents=True, exist_ok=True)
        index = str(cmd.get('index', '00'))
        label = str(cmd.get('label', 'validation'))
        robots = [r for r in cmd.get('robots', []) if r in self._cameras]
        active_keys = ['top_view', *robots]

        for key in active_keys:
            cam = self._cameras[key]
            view_label = TOP_VIEW_LABEL if key == 'top_view' else ROBOT_VIEW_LABELS.get(key, key)
            final_name = video_filename(index, label, view_label, '.mp4')
            final_path = out_dir / final_name
            tmp_path = out_dir / f'.__rec_{os.getpid()}_{final_name}'
            if tmp_path.exists():
                tmp_path.unlink()
            fourcc = self._cv2.VideoWriter_fourcc(*'mp4v')
            writer = self._cv2.VideoWriter(str(tmp_path), fourcc, self._video_fps, cam['res'])
            if not writer.isOpened():
                raise RuntimeError(f'VideoWriter failed to open {tmp_path}')
            cam['writer'] = writer
            cam['tmp_path'] = tmp_path
            cam['final_path'] = final_path
            cam['eye'] = None
            cam['target'] = None
            if key != 'top_view':
                self._update_follow_camera(key, dt_wall=0.5)
            self._set_rp_enabled(cam['rp'], True)

        now = time.monotonic()
        self._active = {
            'id': cmd.get('id', ''),
            'index': index,
            'label': label,
            'robots': robots,
            'active_keys': active_keys,
            'last_step': now,
            'last_write': 0.0,
            'last_sim_step': None,
            'last_sim_write': None,
            'frames': {k: 0 for k in active_keys},
        }
        self._publish_ack({'cmd': 'start', 'id': cmd.get('id', ''), 'ok': True, 'keys': active_keys})
        print(f'[video_recorder] START {index}_{label} keys={active_keys}', flush=True)

    def _finish_recording(self, *, save: bool, cmd_id: str = ''):
        if self._active is None:
            self._publish_ack({'cmd': 'stop_save' if save else 'stop_discard', 'id': cmd_id, 'ok': False, 'files': []})
            return
        files = []
        frames = dict(self._active['frames'])
        label = str(self._active.get('label', 'validation')).strip().replace('/', '_').replace(' ', '_')
        ts = int(time.time())
        for key in self._active['active_keys']:
            cam = self._cameras[key]
            self._set_rp_enabled(cam['rp'], False)
            writer = cam.pop('writer', None)
            tmp_path = cam.pop('tmp_path', None)
            final_path = cam.pop('final_path', None)
            cam['writer'] = cam['tmp_path'] = cam['final_path'] = None
            if writer is not None:
                try:
                    writer.release()
                except Exception:
                    pass
            if tmp_path is not None and tmp_path.exists():
                if save and final_path is not None and frames.get(key, 0) > 0:
                    if final_path.exists():
                        final_path.unlink()
                    os.replace(tmp_path, final_path)
                    files.append(str(final_path))
                elif final_path is not None and frames.get(key, 0) > 0:
                    view_label = TOP_VIEW_LABEL if key == 'top_view' else ROBOT_VIEW_LABELS.get(key, key)
                    partial_path = final_path.parent / f'미완료_{label}_{view_label}_{ts}.mp4'
                    os.replace(tmp_path, partial_path)
                    files.append(str(partial_path))
                else:
                    tmp_path.unlink(missing_ok=True)
        self._active = None
        action = 'stop_save' if save else 'stop_discard'
        self._publish_ack({'cmd': action, 'id': cmd_id, 'ok': True, 'files': files, 'frames': frames})
        print(f'[video_recorder] {action.upper()} files={files} frames={frames}', flush=True)

    def _update_follow_camera(self, rid: str, dt_wall: float):
        from arm_link import robot_base_path, world_pose
        bp = world_pose(robot_base_path(self._robot_cfgs[rid]))
        if bp is None:
            return
        pos, quat = bp
        rx, ry, rz = float(pos[0]), float(pos[1]), float(pos[2])
        w, qx, qy, qz = (float(quat[i]) for i in range(4))
        ryaw = math.atan2(2.0 * (w * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

        cam = self._cameras[rid]
        desired_eye = choose_safe_follow_eye(
            (rx, ry, ryaw), cam['eye'], self._static_aabbs,
            raycast_ok_fn=lambda a, b: self._raycast_ok(rid, a, b),
        )
        desired_target = (rx, ry, max(0.45, rz + 0.60))
        cam['eye'] = smooth_vec(cam['eye'], desired_eye, dt_wall, tau=0.35)
        cam['target'] = smooth_vec(cam['target'], desired_target, dt_wall, tau=0.22)
        m = self._Gf.Matrix4d().SetLookAt(
            self._Gf.Vec3d(*cam['eye']),
            self._Gf.Vec3d(*cam['target']),
            self._Gf.Vec3d(0.0, 0.0, 1.0),
        ).GetInverse()
        cam['xform_op'].Set(m)

    def step(self, sim_time: float | None = None, *, rendered: bool = True):
        import rclpy
        rclpy.spin_once(self._node, timeout_sec=0.0)
        while self._pending_cmds:
            cmd = self._pending_cmds.pop(0)
            action = cmd.get('cmd')
            if action == 'start':
                self._start_recording(cmd)
            elif action == 'stop_save':
                self._finish_recording(save=True, cmd_id=cmd.get('id', ''))
            elif action == 'stop_discard':
                self._finish_recording(save=False, cmd_id=cmd.get('id', ''))

        if self._active is None or not rendered:
            return
        use_sim = sim_time is not None and math.isfinite(sim_time)
        now = time.monotonic()
        if use_sim:
            prev_sim = self._active['last_sim_step']
            dt_cam = max(1e-3, float(sim_time) - prev_sim) if prev_sim is not None and sim_time >= prev_sim else 0.02
            self._active['last_sim_step'] = float(sim_time)
        else:
            dt_cam = max(0.01, now - self._active['last_step'])
        self._active['last_step'] = now

        for key in self._active['active_keys']:
            if key != 'top_view':
                self._update_follow_camera(key, dt_cam)

        # Write frames at 1.0x real-time robot speed using simulation time when playing.
        if use_sim:
            capture, next_mark = should_capture_frame(
                self._active['last_sim_write'], float(sim_time), self._video_fps)
            if not capture:
                return
            self._active['last_sim_write'] = next_mark
        else:
            if now - self._active['last_write'] < (1.0 / self._video_fps) * 0.85:
                return
            self._active['last_write'] = now
        for key in self._active['active_keys']:
            cam = self._cameras[key]
            data = np.asarray(cam['ann'].get_data())
            if data.size == 0 or data.ndim != 3:
                continue
            bgr = self._cv2.cvtColor(data[:, :, :3].astype(np.uint8), self._cv2.COLOR_RGB2BGR)
            cam['writer'].write(bgr)
            self._active['frames'][key] += 1

    def close(self):
        if self._active is not None:
            self._finish_recording(save=False)
        for cam in self._cameras.values():
            self._set_rp_enabled(cam['rp'], False)
        try:
            self._node.destroy_node()
        except Exception:
            pass
