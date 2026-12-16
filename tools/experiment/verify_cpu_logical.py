#!/usr/bin/env python3
"""시험 하네스 · 가짜 Detect/직결 주행 · 통합 합격 근거 아님.

GPU 없는 노트북용 CPU 논리 · OpenUSD 3D 스테이지 · 브리지 프로토콜 통합 검증 스크립트."""
import os
import sys
import tempfile
from pathlib import Path


REPO = Path(__file__).resolve().parents[2]
SHOP = REPO / 'isaacpjt' / 'repair_shop'
for p in (str(SHOP), str(SHOP / 'coop'), str(SHOP / 'tools')):
    if p not in sys.path:
        sys.path.insert(0, p)


def check_openusd_unified_stage(tray_profile='stable') -> dict:
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdUtils
    import clone_spawn
    import spawn
    import unified_env

    cfg = spawn.load_config(tray_profile)
    from shop_config import load_common, scene_path
    base_usd = scene_path(cfg)
    with tempfile.TemporaryDirectory(prefix='unified_usd_check_') as td:
        tmp_usd = Path(td) / base_usd.name
        source_layer = Sdf.Layer.FindOrOpen(str(base_usd))
        layer = Sdf.Layer.CreateAnonymous()
        layer.TransferContent(source_layer)

        def anchor_local(relative):
            asset = base_usd.parent / relative
            return str(asset.resolve()) if relative and asset.is_file() else relative

        UsdUtils.ModifyAssetPaths(layer, anchor_local)
        assert layer.Export(str(tmp_usd)), f'USD 복사 실패: {tmp_usd}'
        front_usd = unified_env.ensure_front_arm_usd(str(tmp_usd), arm_forward=cfg['unified_env']['arm_forward_m'])
        spawned_usd = clone_spawn.build_spawn_scene(front_usd, cfg)
        stage = Usd.Stage.Open(spawned_usd)
        assert not stage.GetCompositionErrors(), stage.GetCompositionErrors()
        active = spawn.active_robot_configs(cfg, stage)
        assert len(active) == 4, f'4대 로봇 활성화 실패: {[r["name"] for r in active]}'
        cfg['robots'] = active
        scene_summary = unified_env.setup_unified_scene(stage, cfg)
        verdict = unified_env.verify_unified_stage(stage, cfg)
        assert verdict['ok'], f'통일 스테이지 검증 실패: {verdict["errors"]}'
        tray_geometry = {}
        if tray_profile == 'pocket':
            from arm_link import robot_base_path

            footprint = load_common('safety/navigation.yaml')['footprint_m']
            extent = [max(abs(point[i]) for point in footprint) for i in range(2)]
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'proxy', 'render'])
            for robot in active:
                root = stage.GetPrimAtPath(f"{robot['prim']}/mid_mount/arm_pedestal")
                base = stage.GetPrimAtPath(robot_base_path(robot, stage))
                parts = [prim for prim in Usd.PrimRange(root) if prim.HasAPI(UsdPhysics.CollisionAPI)]
                assert parts and robot['base_tray_slots'], robot['name']
                bounds = [cache.ComputeRelativeBound(part, base).ComputeAlignedRange() for part in parts]
                xy = [max(max(abs(b.GetMin()[i]), abs(b.GetMax()[i])) for b in bounds) for i in range(2)]
                assert all(x <= limit + 1e-6 for x, limit in zip(xy, extent)), (robot['name'], xy, extent)
                tray_geometry[robot['name']] = {'collision_prims': len(parts), 'half_extent_xy_m': xy}
        return {'scene_summary_keys': list(scene_summary.keys()), 'verdict': verdict, 'tray_geometry': tray_geometry}


def check_formation_corridor_routing() -> dict:
    import math
    import numpy as np
    import spawn
    from leader_follower_ctrl import FormationTransportController

    bumper = spawn.load_config()['unified_env']['bumper_transport']
    px, py = bumper['pickup_stand']['xy']
    cx, cy = bumper['corridor_xy']

    ft = FormationTransportController()
    ft.lock_formation(
        b_L_xy=np.array([px + 1.24, py - 0.62]),
        yaw_L=math.pi / 2.0,
        b_F_xy=np.array([px - 1.24, py - 0.62]),
        yaw_F=math.pi / 2.0,
        p_L_cmd_top=np.array([px + 0.845, py + 0.05, 0.59]),
        R_L_cmd_top=np.eye(3),
        est_bumper_xy=np.array([px, py]),
        est_bumper_v_axis=np.array([0.0, 1.0]),
    )
    out = {}
    for bay, stand in bumper['receiving_stands'].items():
        xy = stand['xy']
        segs = ft.plan_waypoints_to_place(
            np.array(xy, float),
            math.pi / 2.0,
            retreat_m=0.95,
            corridor_waypoints=[(cx, cy, math.pi / 2.0), (xy[0], cy, math.pi / 2.0)],
        )
        assert len(segs) == 5, f'{bay}: expected 5 segments, got {len(segs)}'
        # 모든 구간의 시작/끝이 Station1([-4.5,0.5]x[0.1,6.9]) 밖인지 확인
        for seg in segs:
            for pt in (seg['c_start'], seg['c_end']):
                assert not (-4.6 <= pt[0] <= 0.6 and 0.0 <= pt[1] <= 7.0), f'Station1 침범: {pt}'
        out[bay] = [s['name'] for s in segs]
    return out


if __name__ == '__main__':
    import argparse
    import json

    parser = argparse.ArgumentParser()
    parser.add_argument('--tray-profile', choices=('stable', 'pocket'), default='stable')
    args = parser.parse_args()
    res = {
        'openusd_stage': check_openusd_unified_stage(args.tray_profile),
        'corridor_routing': check_formation_corridor_routing(),
    }
    print(json.dumps(res, indent=2, ensure_ascii=False))
    print('CPU_LOGICAL_STAGE_CHECKS_PASS')
