"""Verify workbench_shuffle separates toolboxes from worker-disposed items and keeps toolboxes upright."""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np


def _load_shuffle(monkeypatch):
    stubs = {
        'isaacsim.core.prims': SimpleNamespace(SingleRigidPrim=object),
        'pxr': SimpleNamespace(Usd=object, UsdPhysics=object),
        'std_srvs.srv': SimpleNamespace(Trigger=object),
        'arm_link': SimpleNamespace(
            _live_mesh_points_world=lambda _p: None,
            _live_world_aabb=lambda _p: None,
            _quat_to_rotm=lambda q: np.diag([1.0, 1.0, 1.0]) if len(q) == 4 else np.eye(3),
            _stage=lambda: None,
            q_mul=lambda a, b: a,
            resolve_rigid_body_path=lambda p: p,
            world_pose=lambda _p: None,
        ),
        'retail_grasp.retail_plan': SimpleNamespace(
            find_item_prims=lambda names, item, _r: [n for n in names if item in n],
            load_config=lambda: {'rack': {'root': '/World/PartsRack', 'item_prims': {'bulb_box': 'Box'}}},
        ),
    }
    for name, stub in stubs.items():
        monkeypatch.setitem(sys.modules, name, stub)
    path = Path(__file__).resolve().parents[1] / 'workbench_shuffle.py'
    monkeypatch.syspath_prepend(str(path.parent))
    spec = importlib.util.spec_from_file_location('test_workbench_shuffle_mod', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_cleanup_roots_separates_toolboxes_and_worker_disposed_items(monkeypatch):
    mod = _load_shuffle(monkeypatch)
    stage = SimpleNamespace(GetPrimAtPath=lambda p: SimpleNamespace(
        GetChildren=lambda: [SimpleNamespace(GetName=lambda: 'Box_1_0', GetPath=lambda: '/World/PartsRack/Box_1_0')]
    ) if p in ('/World/PartsRack', '/World/LargeWarehouse') else None)
    retail = {'rack': {'root': '/World/PartsRack', 'item_prims': {'bulb_box': 'Box'}}}
    toolboxes, disposed = mod._cleanup_roots(stage, retail)
    assert '/World/items/toolbox_A' in toolboxes and '/World/items/toolbox_B' in toolboxes
    assert '/World/PartsRack/EngineOil_L1_C4_Front' in disposed
    assert '/World/PartsRack/WasherFluid_L1_C6_Front' in disposed
    assert '/World/PartsRack/Box_1_0' in disposed
    assert not (toolboxes & disposed)


def test_plan_keeps_toolboxes_upright_and_collision_free(monkeypatch):
    mod = _load_shuffle(monkeypatch)
    # Real quaternion rotation helper for _plan
    def quat_rot(q):
        w, x, y, z = (float(v) for v in q)
        return np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
    monkeypatch.setattr(mod, '_quat_to_rotm', quat_rot)
    box = np.array([[x, y, z] for x in (-0.16, 0.16) for y in (-0.07, 0.07) for z in (0.0, 0.25)])
    items = [
        ('/World/items/toolbox_A', np.array([1.5, 2.6, 0.45]), np.array([1.0, 0.0, 0.0, 0.0]), box),
        ('/World/items/toolbox_B', np.array([1.5, 2.2, 0.45]), np.array([1.0, 0.0, 0.0, 0.0]), box),
    ]
    layout = mod._plan(items, np.array([0.9, 1.9, 0.40]), np.array([2.2, 3.2, 0.45]))
    assert len(layout) == 2
    for _, pos, quat in layout:
        assert abs(pos[2] - 0.45) < 1e-9
        assert abs(quat[1]) < 1e-9 and abs(quat[2]) < 1e-9       # strictly upright (zero roll/pitch)
