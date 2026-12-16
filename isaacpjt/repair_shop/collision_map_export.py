"""Export the live PhysX scene at the laser plane and over a collision volume."""

from pathlib import Path

import carb
from omni.physx import get_physx_scene_query_interface
import omni.usd
from pxr import Gf, Usd, UsdGeom

from arm_link import world_pose

RESOLUTION = 0.05
ORIGIN = (-21.0, -13.0)
WIDTH, HEIGHT = 1000, 520


def export(robots, directory):
    out = Path(directory)
    out.mkdir(parents=True, exist_ok=True)
    query = get_physx_scene_query_interface()
    ignored_roots = tuple(robot["prim"] + "/" for robot in robots)
    sensor = world_pose(f'{robots[0]["prim"]}/chassis_link/RtxLidar')
    if sensor is None:
        raise RuntimeError("PhysX laser prim is missing")
    height = float(sensor[0][2])
    orientation = carb.Float4(0.0, 0.0, 0.0, 1.0)
    # 바닥 크기는 장면에서 읽는다 (정비소 크기가 바뀌어도 이 파일을 고치지 않게)
    boxes = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    stage = omni.usd.get_context().get_stage()
    floor, apron = (boxes.ComputeWorldBound(stage.GetPrimAtPath(p)).ComputeAlignedRange()
                    for p in ('/World/Floor', '/World/ExteriorApron'))

    def within(box, x, y, grow=0.0):
        lo, hi = box.GetMin(), box.GetMax()
        return lo[0] - grow <= x <= hi[0] + grow and lo[1] - grow <= y <= hi[1] + grow

    occupied = False

    def on_hit(hit):
        nonlocal occupied
        path = str(hit.rigid_body)
        if not any(path.startswith(root) or path == root[:-1] for root in ignored_roots):
            occupied = True
            return False
        return True

    laser = bytearray()
    safety = bytearray()
    half_cell = RESOLUTION / 2
    laser_half = Gf.Vec3f(half_cell, half_cell, 0.005)
    safety_half = Gf.Vec3f(half_cell, half_cell, 0.725)
    for row in range(HEIGHT - 1, -1, -1):
        y = ORIGIN[1] + (row + 0.5) * RESOLUTION
        for col in range(WIDTH):
            x = ORIGIN[0] + (col + 0.5) * RESOLUTION
            # Unknown outside the authored shop floor and vehicle apron.
            inside = within(floor, x, y) or within(apron, x, y)
            near_floor = within(floor, x, y, 0.3) or within(apron, x, y)
            if not near_floor:
                laser.append(205)
                safety.append(0)
                continue
            occupied = False
            query.overlap_box(laser_half, Gf.Vec3f(x, y, height), orientation, on_hit, False)
            laser.append(0 if occupied else (254 if inside else 205))
            occupied = False
            query.overlap_box(safety_half, Gf.Vec3f(x, y, 0.775), orientation, on_hit, False)
            safety.append(0 if occupied or not inside else 254)
    if not (0 < laser.count(0) < len(laser) and 0 < safety.count(254) < len(safety)):
        raise RuntimeError("PhysX returned an empty collision projection")
    for name, image in (("shop", laser), ("shop_collision", safety)):
        (out / f"{name}.pgm").write_bytes(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode() + image)
        (out / f"{name}.yaml").write_text(
            f"image: {name}.pgm\nresolution: {RESOLUTION}\n"
            f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\nnegate: 0\n"
            "occupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n"
        )
    print(f"Exported PhysX occupancy, laser plane z={height:.4f} m, safety z=[0.05, 1.50] m", flush=True)
