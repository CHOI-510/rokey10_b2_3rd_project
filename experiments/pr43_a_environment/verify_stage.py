"""Compare legacy and trial layouts using OpenUSD with zero simulation steps."""
from pathlib import Path
import sys

from pxr import Usd, UsdPhysics

SHOP = Path(__file__).resolve().parents[2] / 'isaacpjt' / 'repair_shop'
sys.path.insert(0, str(SHOP))

from spawn import load_config, select_robots
from tool_setup import spawn_tool_layout
from unified_env import setup_unified_scene


def main():
    cfg = load_config()
    select_robots(cfg, 'robot1')
    scene = str(SHOP / cfg['env_usd'])
    baseline = Usd.Stage.Open(scene)
    trial = Usd.Stage.Open(scene)
    for stage in (baseline, trial):
        spawn_tool_layout(stage, cfg['tool_layout'])
    setup_unified_scene(trial, cfg)
    for prim in baseline.Traverse():
        assert trial.GetPrimAtPath(prim.GetPath()).IsActive(), prim.GetPath()
    assert not baseline.GetPrimAtPath('/World/IntegrationPayloads')
    payloads = trial.GetPrimAtPath('/World/IntegrationPayloads').GetChildren()
    assert {p.GetName() for p in payloads} == cfg['unified_env']['trial_items'].keys()
    assert all(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in payloads)
    tray = trial.GetPrimAtPath('/World/robot1/chassis_link/integration_tray')
    assert not tray.HasAPI(UsdPhysics.RigidBodyAPI)
    assert sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in tray.GetChildren()) == 6
    assert all(tray.GetChild(target) for target in ('tool', 'cargo'))
    assert not baseline.GetRootLayer().dirty
    print('PASS OpenUSD: 5 rigid payloads, 6 tray colliders, 2 placement targets, 0 simulation steps')


if __name__ == '__main__':
    main()
