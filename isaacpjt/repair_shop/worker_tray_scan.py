"""작업자 트레이 스캔 (Isaac 런타임) — 손목 D455 깊이로 트레이 점유를 읽고 worker_tray_layout 으로 빈 자리를 고른다.

arm_link.ArmTask 가 내려놓기 직전(팔이 빈 채로 트레이를 내려다보는 자세)에 `TrayScanner.poll()` 을 프레임마다 부른다.
렌더 프로덕트는 만든 직후 몇 프레임은 빈 영상이라 워밍업 프레임을 센 뒤 읽는다.
"""
from __future__ import annotations

import numpy as np

WARMUP_FRAMES = 12
# Depth render products stay alive for the whole session, one per camera and width. Destroying one
# while the simulation runs breaks every Replicator annotator read and camera created afterwards
# (Isaac Sim 5.1), so the next robot's wrist camera never delivers a frame.
_DEPTH_SOURCES = {}
_CV_FROM_USD = np.diag([1.0, -1.0, -1.0])      # USD 카메라(-z 전방, +y 위) → OpenCV(+z 전방, +y 아래)


def quat_to_rotm(q):
    w, x, y, z = (float(v) for v in q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class TrayScanner:
    """한 번의 스캔 = 인스턴스 하나. poll() 이 None 이면 아직 준비 중이다."""

    def __init__(self, cam_prim: str, world_pose, width: int = 640):
        self.cam_prim = cam_prim
        self._world_pose = world_pose
        self.width = int(width)
        self._frames = 0
        self._rp = None
        self._ann = None
        self.error = None

    def _setup(self):
        import omni.replicator.core as rep
        import omni.usd
        from pxr import UsdGeom
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(self.cam_prim)
        if not prim or not prim.IsValid():
            self.error = 'wrist_camera_not_found'
            return
        cam = UsdGeom.Camera(prim)
        f_mm = float(cam.GetFocalLengthAttr().Get())
        hap = float(cam.GetHorizontalApertureAttr().Get())
        vap = float(cam.GetVerticalApertureAttr().Get())
        self.height = max(1, int(round(self.width * vap / max(hap, 1e-6))))
        self.fx = self.width * f_mm / max(hap, 1e-6)
        key = (self.cam_prim, self.width, self.height)
        if key not in _DEPTH_SOURCES:
            render_product = rep.create.render_product(self.cam_prim, (self.width, self.height))
            annotator = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
            annotator.attach(render_product)
            _DEPTH_SOURCES[key] = (render_product, annotator)
        self._rp, self._ann = _DEPTH_SOURCES[key]
        try:
            self._rp.hydra_texture.set_updates_enabled(True)
        except Exception:
            pass

    def poll(self):
        """None = 대기, dict = 완료 (depth · 카메라 pose · 내부 파라미터), error 가 있으면 실패."""
        if self.error:
            return None
        if self._rp is None:
            self._setup()
            return None
        self._frames += 1
        if self._frames < WARMUP_FRAMES:
            return None
        data = self._ann.get_data()
        if data is None:
            return None
        depth = np.asarray(data, float)
        if depth.ndim != 2 or not np.isfinite(depth).any():
            return None
        pose = self._world_pose(self.cam_prim)
        if pose is None:
            self.error = 'wrist_camera_pose_unavailable'
            return None
        self.close()
        return {'depth': depth, 'camera_position': np.asarray(pose[0], float),
                'camera_rotation': quat_to_rotm(pose[1]) @ _CV_FROM_USD, 'fx': self.fx, 'fy': self.fx}

    def close(self):
        """Release this scan. The shared render product stays alive; see _DEPTH_SOURCES."""
        if self._rp is not None:
            try:
                self._rp.hydra_texture.set_updates_enabled(False)
            except Exception:
                pass
        self._rp = self._ann = None
