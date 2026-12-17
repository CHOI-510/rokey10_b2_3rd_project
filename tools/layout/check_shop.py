#!/usr/bin/env python3
"""장면 · 에셋 목록 · 좌표 · 지도가 서로 맞는지 Isaac 없이 검사한다. 장면이나 좌표를 바꾼 PR 은 올리기 전에 실행한다.

  pip install usd-core numpy scipy pillow pyyaml opencv-python-headless
  python3 tools/layout/check_shop.py            # 어긋나면 종료 코드 1

1. 에셋: 파일 한 벌 · 목록의 크기와 실제 크기 · 장면이 목록의 파일을 쓰는지
2. 지도: robotics/repair_navigation/maps 가 지금 장면과 같은지 (다르면 scene_map.py --write robotics/repair_navigation/maps)
3. 장소: 로봇이 섰을 때 구조물과 겹치지 않는지
4. 범퍼 협동 운반: 두 로봇과 범퍼가 지나는 자리가 비어 있는지
"""
import fnmatch
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from pxr import Sdf, Usd, UsdGeom

ROOT = Path(__file__).resolve().parents[2]
SHOP = ROOT / 'isaacpjt/repair_shop'
sys.path.insert(0, str(Path(__file__).resolve().parent))
import scene_map  # noqa: E402

TOL = 0.005                          # 에셋 크기 허용 차이 [m]
CLEAR = 0.05                         # 로봇 · 범퍼와 구조물 사이 최소 여유 [m]
BASE = (0.52, 0.42)                  # 로봇 반길이 · 반폭 (nav2_params.yaml footprint)
errors = []


def check(ok, text):
    print(('OK   ' if ok else 'FAIL ') + text)
    if not ok:
        errors.append(text)


def size(stage, prim):
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(prim).ComputeAlignedRange()
    return np.array(r.GetSize())


def check_assets(assets, scene):
    cat = assets.load_assets()
    files = {Path(v['file']).name: k for k, v in cat['assets'].items() if v.get('file') and not v.get('external')}
    for f, name in files.items():
        path = assets.asset_path(name)
        same = [p for p in ROOT.glob(f'*/**/{f}') if 'experiments' not in p.parts]
        check(same == [path], f'{name}: 파일 한 벌 ({", ".join(str(p.relative_to(ROOT)) for p in same)})')
        st = Usd.Stage.Open(str(path))
        got = size(st, st.GetDefaultPrim() or st.GetPseudoRoot())
        if abs(float(st.GetMetadata('metersPerUnit') or 1) - .01) < 1e-9 and max(got) > 20:
            got = got * .01
        want = np.array(cat['assets'][name]['size_m'])
        if name != 'car_lift':                       # 저작 축이 Y-up 이라 장면에서 돌려 쓴다
            check(np.abs(got - want).max() <= TOL, f'{name}: 크기 {np.round(got, 3).tolist()} (목록 {want.tolist()})')
    layer = Sdf.Layer.FindOrOpen(str(scene))
    for ref in sorted(r for r in layer.GetExternalReferences() if r and not r.startswith('people/')):
        target = (scene.parent / ref).resolve()
        check(target.name in files and target == assets.asset_path(files[target.name]), f'장면 참조 {ref}')
    st = Usd.Stage.Open(str(scene))
    for name, a in cat['assets'].items():
        if a.get('scene_prim'):
            prims = [p for p in st.Traverse() if fnmatch.fnmatchcase(str(p.GetPath()), a['scene_prim'])
                     and len(str(p.GetPath()).split('/')) == len(a['scene_prim'].split('/'))]
            bad = [str(p.GetPath()) for p in prims if np.abs(size(st, p) - np.array(a['size_m'])).max() > TOL]
            check(prims and not bad, f'{name}: 장면 안 {len(prims)}개 크기 일치' + (f' · 다른 것 {bad[:3]}' if bad else ''))


def box(x, y, yaw, hx, hy, ahead=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + (a + ahead) * c - b * s, y + (a + ahead) * s + b * c)
                     for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))])


def gap(a, b):
    """볼록 다각형 사이 거리 (겹치면 음수)."""
    best = -math.inf
    for p in (a, b):
        for i in range(len(p)):
            e = p[(i + 1) % len(p)] - p[i]
            n = np.array([e[1], -e[0]]) / (np.linalg.norm(e) or 1)
            u, v = a @ n, b @ n
            best = max(best, v.min() - u.max(), u.min() - v.max())
    return best


def nearest(shape, obstacles):
    best = (math.inf, '')
    lo, hi = shape.min(0), shape.max(0)
    for path, o in obstacles:                        # 바깥 상자끼리 이미 더 멀면 자세히 재지 않는다
        if max((o.min(0) - hi).max(), (lo - o.max(0)).max()) < best[0]:
            best = min(best, (gap(shape, o), path))
    return best


def main():
    spec = importlib.util.spec_from_file_location('shop_config', SHOP / 'shop_config.py')
    shop = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(shop)
    cfg = yaml.safe_load((SHOP / 'sim_config.yaml').read_text(encoding='utf-8'))
    check_assets(shop, shop.scene_path(cfg))

    stage = scene_map.load_stage()
    for k, m in scene_map.build(stage).items():
        r = scene_map.compare(m, scene_map.read_pgm(scene_map.MAPS / f'{k}.pgm'))
        check(max(r.values()) <= 40, f'지도 {k}.pgm 과 장면 {r}')

    prims = scene_map.triangles(stage)
    solid = [(p, np.array(q)) for p, q in scene_map.footprints(prims, scene_map.BANDS['shop_collision'])
             if len(q) > 2 and '/Floor' not in p and '/ExteriorApron' not in p]
    for name in shop.load_locations():
        d, what = nearest(box(*shop.location(name), *BASE), solid)
        check(d >= CLEAR, f'{name}: 구조물까지 {d:.2f} m' + (f' ({what})' if d < CLEAR else ''))

    # 협동 운반: 실행기와 같은 계획 함수로 경로를 만들고 두 로봇 · 범퍼를 따라가 본다
    import leader_follower_ctrl as lf
    b = cfg['unified_env']['bumper_transport']
    px, py = b['pickup_stand']['xy']
    yaw = math.radians(b['pickup_stand'].get('station_yaw_deg', 90.0))
    cx, cy = b['corridor_xy']
    depth, width, _ = shop.size_m('front_bumper')
    moving = [(p, o) for p, o in solid if '/coop_bumper' not in p]
    stands = ('fixture_bumper_stand', 'fixture_place_stand')
    ft = lf.FormationTransportController()
    ft.lock_formation(np.array([px - 1.24, py - .62]), yaw, np.array([px + 1.24, py - .62]), yaw,
                      np.array([px - .84, py, .59]), np.eye(3), np.array([px, py]), np.array([0., 1.]))
    for tray, rec in b['receiving_stands'].items():
        rx, ry = rec['xy']
        ryaw = math.radians(rec.get('station_yaw_deg', 90.0))
        segs = ft.plan_waypoints_to_place(np.array([rx, ry], float), ryaw, retreat_m=.95, corridor_waypoints=[
            (cx, cy, math.pi / 2), (cx, cy, 0.), (rx, cy, 0.), (rx, cy, ryaw)])
        worst = (math.inf, '', None)
        for seg in segs:
            turn = math.atan2(math.sin(seg['dtheta_end'] - seg['dtheta_start']), math.cos(seg['dtheta_end'] - seg['dtheta_start']))
            for u in np.linspace(0, 1, 60):
                c = seg['c_start'] + u * (seg['c_end'] - seg['c_start'])
                th = yaw + seg['dtheta_start'] + u * turn
                side = np.array([math.sin(th), -math.cos(th)])
                for s in (-1, 1):
                    q = c + s * 1.24 * side
                    worst = min(worst, (*nearest(box(*q, th, *BASE), moving), seg['name']), key=lambda t: t[0])
                load = [(p, o) for p, o in moving if not any(k in p for k in stands)]   # 범퍼는 거치대 위로 지난다
                worst = min(worst, (*nearest(box(*c, th, depth / 2, width / 2, .62), load), seg['name']), key=lambda t: t[0])
        check(worst[0] >= CLEAR, f'범퍼 운반 → {tray}: 가장 가까운 곳 {worst[0]:.2f} m ({worst[2]} · {worst[1]})')
    print(f'\n{"실패 " + str(len(errors)) + "건" if errors else "모두 통과"}')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
