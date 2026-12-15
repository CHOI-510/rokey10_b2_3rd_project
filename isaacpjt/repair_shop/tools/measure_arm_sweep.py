#!/usr/bin/env python3
"""j1(어깨 회전)을 돌릴 때 팔 아래쪽이 쓸고 지나가는 반경을 측정한다 (흡착 로봇 박스 홈 위치 결정용).

  ISAAC/python.sh tools/measure_arm_sweep.py --robot robot3 [--box-top 0.20] [--out FILE.json]

통합 장면(spawn_world + unified_env)을 연 뒤 팔을 홈 자세(arm_motion._HOME)로 두고, 팔 링크 메시 점 중
홈 윗면(받침 블록 윗면)에서 box-top(m) 이하 높이의 점이 j1 축(UR 베이스 중심)에서 얼마나 먼지 본다.
j1 은 축 둘레 회전이므로 반경만 알면 쓸고 지나가는 원이 정해진다.
"""
import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))
ap = argparse.ArgumentParser()
ap.add_argument('--robot', default='robot3')
ap.add_argument('--box-top', type=float, default=0.20, help='홈 윗면 위로 박스가 올라오는 높이 (m)')
ap.add_argument('--out', default='')
args, kit_args = ap.parse_known_args()
kit_args.append('--/app/useFabricSceneDelegate=false')

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True, 'extra_args': kit_args})
import numpy as np  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from spawn import load_config, spawn_world  # noqa: E402

cfg = load_config()
world = spawn_world(cfg)
world.reset()
from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

stage = get_current_stage()
rprim = next(r['prim'] for r in cfg['robots'] if r['name'] == args.robot)
root = next(p for p in Usd.PrimRange(stage.GetPrimAtPath(rprim)) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
art = Articulation(str(root.GetPath()))
names = list(art.dof_names)
HOME = np.deg2rad([0, -95, 130, 55, 90, 0])
pre = 'ur_' if 'ur_shoulder_pan_joint' in names else ''
idx = [names.index(pre + n) for n in ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                                       'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')]
q = art.get_dof_positions().numpy().copy()
q[0, idx] = HOME
art.set_dof_positions(q)
art.set_dof_position_targets(q)
for _ in range(240):
    world.step(render=False)

tc = Usd.TimeCode.Default()
base = UsdGeom.Xformable(stage.GetPrimAtPath(f'{rprim}/ur_base_link')).ComputeLocalToWorldTransform(tc)
inv = base.GetInverse()
rim_z = -0.003                                  # 받침 블록 윗면 = UR 베이스 밑 3 mm (UR 베이스 프레임 z)
res = {}
for n in ('ur_base_link_inertia', 'ur_shoulder_link', 'ur_upper_arm_link', 'ur_forearm_link', 'ur_wrist_1_link',
          'ur_wrist_2_link', 'ur_wrist_3_link', 'gripper_ur_to_robotiq_link'):
    link = stage.GetPrimAtPath(f'{rprim}/{n}')
    if not link.IsValid():
        continue
    pts = []
    for p in Usd.PrimRange(link, Usd.TraverseInstanceProxies()):
        if p.IsA(UsdGeom.Mesh):
            P = UsdGeom.Mesh(p).GetPointsAttr().Get()
            if P:
                L = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(tc) * inv
                pts += [tuple(L.Transform(Gf.Vec3d(*x))) for x in P]
    if not pts:
        continue
    a = np.array(pts)
    r = np.hypot(a[:, 0], a[:, 1])
    low = a[:, 2] <= rim_z + args.box_top
    res[n] = {'z_min_m': round(float(a[:, 2].min() - rim_z), 3), 'z_max_m': round(float(a[:, 2].max() - rim_z), 3),
              'r_max_below_boxtop_m': round(float(r[low].max()), 3) if low.any() else None}
below = [v['r_max_below_boxtop_m'] for v in res.values() if v['r_max_below_boxtop_m'] is not None]
out = {'robot': args.robot, 'pose': 'arm_motion._HOME deg [0,-95,130,55,90,0]', 'box_top_above_rim_m': args.box_top,
       'links': res, 'sweep_radius_m': round(max(below), 3) if below else None}
print('[sweep] ' + json.dumps(out, ensure_ascii=False), flush=True)
if args.out:
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=2))
app.close()
