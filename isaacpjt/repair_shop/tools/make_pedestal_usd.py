#!/usr/bin/env python3
"""일체형 페데스탈 + 트레이 홈을 독립 USD 로 굽는다 (assets/pedestal/pedestal_{gripper,suction}.usda).

  ISAAC/python.sh tools/make_pedestal_usd.py            # 두 변형 생성
  ISAAC/python.sh tools/make_pedestal_usd.py --check    # 커밋된 USD 가 코드(TRAY_LAYOUTS)와 같은지만 비교

장면(front_arm 사본)을 열어 robot1 의 top_link 윗면에 맞춘 블록을 coop/robot_hardware.build_tray_pedestal 로 만든 뒤
그 prim 만 mid_mount 프레임 그대로 새 USD 로 복사한다. 시뮬레이션은 이 USD 를 mid_mount/arm_pedestal 에 참조한다
(load_tray_pedestal_usd). 홈 치수는 TRAY_LAYOUTS 를 고친 뒤 이 도구를 다시 실행해 갱신한다.
"""
import argparse
import hashlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))
from shop_config import asset_path

ap = argparse.ArgumentParser()
ap.add_argument('--scene', default=str(asset_path('repair_shop')))
ap.add_argument('--check', action='store_true')
args, kit_args = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True, 'extra_args': kit_args})
from pxr import Gf, Sdf, Usd, UsdGeom  # noqa: E402

import robot_hardware as rh  # noqa: E402
from unified_env import ensure_front_arm_usd  # noqa: E402

scene = ensure_front_arm_usd(args.scene, arm_forward=0.25)
stage = Usd.Stage.Open(scene)
ROBOT = '/World/robot1'
out_dir = rh.PEDESTAL_USD_DIR
out_dir.mkdir(parents=True, exist_ok=True)
rc = 0
for variant in rh.TRAY_LAYOUTS:
    tmp = f'{ROBOT}/mid_mount/_bake_{variant}'
    info = rh.build_tray_pedestal(stage, ROBOT, tmp, rh.PEDESTAL_USD_DZ, variant=variant)
    dst = out_dir / f'pedestal_{variant}.usda'
    out = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(out, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(out, 1.0)
    Sdf.CreatePrimInLayer(out.GetRootLayer(), '/PedestalTray').specifier = Sdf.SpecifierDef
    Sdf.CopySpec(stage.GetRootLayer(), Sdf.Path(tmp), out.GetRootLayer(), Sdf.Path('/PedestalTray'))
    root = out.GetPrimAtPath('/PedestalTray')
    for pr in out.Traverse():                          # CopySpec 은 관계 대상 경로를 바꾸지 않으므로 재질 바인딩을 새 경로로
        for rel in pr.GetRelationships():
            tg = [Sdf.Path(str(t).replace(tmp, '/PedestalTray')) for t in rel.GetTargets()]
            if tg and any(tmp in str(t) for t in rel.GetTargets()):
                rel.SetTargets(tg)
    root.SetTypeName('Xform')
    out.SetDefaultPrim(root)
    root.SetCustomDataByKey('tray', {'variant': variant, 'block_m': Gf.Vec3d(*info['block_m']),
                                     'baked_dz_m': rh.PEDESTAL_USD_DZ, 'frame': 'mid_mount',
                                     'source': 'tools/make_pedestal_usd.py'})
    from pxr import UsdShade
    probe = next(p for p in out.Traverse() if p.GetName().startswith('layer0_') or p.GetName() == 'block')
    bm = UsdShade.MaterialBindingAPI(probe).ComputeBoundMaterial('physics')[0]
    print(f'[pedestal] {variant}: 충돌체 {probe.GetName()} 의 물리 재질 = {bm.GetPath() if bm else None}', flush=True)
    assert bm and str(bm.GetPath()) == '/PedestalTray/rubber_mat', '고무 재질 바인딩 실패'
    text = out.GetRootLayer().ExportToString()
    if args.check:
        same = dst.is_file() and hashlib.sha256(dst.read_bytes()).hexdigest() == hashlib.sha256(text.encode()).hexdigest()
        print(f'[pedestal] {dst.name}: {"일치" if same else "!! 다름 (재생성 필요)"}', flush=True)
        rc |= 0 if same else 1
    else:
        dst.write_text(text)
        print(f'[pedestal] {dst} · block {info["block_m"]} · {dst.stat().st_size} B · prim {info["parts_count"]}', flush=True)
app.close()
sys.exit(rc)
