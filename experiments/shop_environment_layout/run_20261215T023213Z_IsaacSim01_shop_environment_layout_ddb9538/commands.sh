#!/usr/bin/env bash
set -euo pipefail
cd /home/rokey/3rd_project_ws_envpr
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin /home/rokey/isaacsim/python.sh experiments/shop_environment_layout/configure_shop_assets.py
python3 - <<'PY'
import yaml
from pathlib import Path
for path in ('repair_common/config/equipment.yaml', 'repair_common/config/locations.yaml', 'isaacpjt/repair_shop/sim_config.yaml'):
    yaml.safe_load(Path(path).read_text())
print('PASS YAML: equipment.yaml, locations.yaml, sim_config.yaml')
PY
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin /home/rokey/isaacsim/python.sh -c 'from pxr import Usd,UsdGeom,UsdPhysics,UsdShade; s=Usd.Stage.Open("isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd"); c=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_]); boxes=[p for p in s.Traverse() if p.GetName().startswith("StockBox_")]; assert len(boxes)==36; assert sum(p.GetName().endswith("_L") for p in boxes)==18 and sum(p.GetName().endswith("_S") for p in boxes)==18
for p in boxes:
 k=p.GetName().rsplit("_",1)[-1]; size=tuple(round(float(v),3) for v in p.GetAttribute("xformOp:scale").Get()); exp=(.34,.26,.30) if k=="L" else (.24,.18,.15); mass=UsdPhysics.MassAPI(p).GetMassAttr().Get(); assert size==exp and abs(mass-(5 if k=="L" else 1))<1e-6; assert UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
for b in range(3):
 for l in range(2):
  row=sorted((p for p in boxes if p.GetName().startswith(f"StockBox_{b}_{l}_")),key=lambda p:int(p.GetName().split("_")[3])); assert [p.GetName().rsplit("_",1)[-1] for p in row]==["L"]*3+["S"]*3; centers=[float(p.GetAttribute("xformOp:translate").Get()[1]) for p in row]; widths=[float(p.GetAttribute("xformOp:scale").Get()[1]) for p in row]; assert all(abs((centers[i+1]-widths[i+1]/2)-(centers[i]+widths[i]/2)-.15)<1e-5 for i in range(5))
wr=c.ComputeWorldBound(s.GetPrimAtPath("/World/LargeWarehouse")).ComputeAlignedRange(); wall=c.ComputeWorldBound(s.GetPrimAtPath("/World/WallLeft")).ComputeAlignedRange(); pr=s.GetPrimAtPath("/World/PartsRack"); pb=c.ComputeWorldBound(pr).ComputeAlignedRange(); assert abs(float(wr.GetMin()[0]-wall.GetMax()[0]))<1e-5 and abs(float(pb.GetMin()[0]+17))<1e-4 and abs(float(pb.GetMax()[0]+13))<1e-4 and abs(float(pb.GetMax()[1]-12))<1e-4; assert not s.GetPrimAtPath("/World/TransferStation").IsValid() and not s.GetPrimAtPath("/World/ForkliftSpawn").IsValid(); assert sum(1 for p in s.Traverse() if p.GetName()=="LampShape_Bulbe")==64; print("PASS scene: 36 S/L boxes, exact sizes and masses, grouped rows, 0.15m gaps"); print("PASS placement: large rack touches WallLeft; bulb rack X=-15m and touches WallTop"); print("PASS assets: 64 Ampoule icons, toolbox references/handles checked by configure_shop_assets.py; transfer table/forklift spawn absent")'
git diff --check
