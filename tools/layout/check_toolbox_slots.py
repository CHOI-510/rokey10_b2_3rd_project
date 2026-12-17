from collections import Counter
from pathlib import Path
import sys
from pxr import Usd, UsdGeom, UsdPhysics
import yaml
REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'isaacpjt/repair_shop'))
from shop_config import scene_path, toolbox_slots
from unified_env import setup_unified_scene
from worker_motion import restore_tablet_pose
cfg = yaml.safe_load((REPO / 'isaacpjt/repair_shop/sim_config.yaml').read_text())
stage = Usd.Stage.Open(str(scene_path(cfg)))
restore_tablet_pose(stage, cfg['worker_tablet'])
for prop in cfg['worker_tablet']['props']:
    value = stage.GetPrimAtPath(prop).GetAttribute('xformOp:translate').Get()
    assert list(value) == cfg['worker_tablet']['local_xyz_m']
summary = setup_unified_scene(stage, {**cfg, 'robots': []})
slots = toolbox_slots()
assert set(summary['tool_table_items']) == set(slots)
assert len(slots) == 8
assert set(Counter((s['rack'], s['item']) for s in slots.values()).values()) == {2}
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
top = cache.ComputeWorldBound(stage.GetPrimAtPath('/World/ToolTable/Top')).ComputeAlignedRange()
for slot in slots.values():
    prim = stage.GetPrimAtPath(slot['prim'])
    assert prim.HasAPI(UsdPhysics.RigidBodyAPI)
    assert any(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(prim))
    bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    for axis in (0, 1):
        assert top.GetMin()[axis] <= bounds.GetMin()[axis] <= bounds.GetMax()[axis] <= top.GetMax()[axis]
    print(prim.GetPath(), bounds)
print('PASS: 8 dynamic toolbox prims within tabletop footprint')
