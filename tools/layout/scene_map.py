#!/usr/bin/env python3
"""장면 USD 의 충돌체를 5 cm 격자로 투영한 지도를 Isaac 없이 만든다 (pip install usd-core numpy scipy pillow pyyaml opencv-python-headless).

  python3 tools/layout/scene_map.py --compare                 # 지금 지도 파일과 장면이 맞는지
  python3 tools/layout/scene_map.py --write <폴더>             # shop · shop_collision pgm/yaml 저장
격자 · 높이 · 건물 안 규칙은 isaacpjt/repair_shop/collision_map_export.py (PhysX 실측) 와 같다.
근사값이다: 최종 지도는 run_sim.py --export-collision-maps 로 확인한다.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw
from pxr import Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parents[2]
SHOP = ROOT / 'isaacpjt/repair_shop'
MAPS = ROOT / 'robotics/repair_navigation/maps'
RES, ORIGIN, WIDTH, HEIGHT = 0.05, (-21.0, -13.0), 1000, 520
BANDS = {'shop': (0.595, 0.605), 'shop_collision': (0.05, 1.50)}      # 레이저 평면(0.60) · 충돌 높이 [m] · #85 PhysX 지도와 맞는 값
SUB = 4                                                             # 격자 한 칸을 나눠 그리는 배수


def load_stage(path=None, runtime=True):
    """장면 + 실행할 때 생기는 물체(리프트 · 공구 · 범퍼 거치대). 메모리에서만 조립하고 파일은 저장하지 않는다."""
    for p in (SHOP, SHOP / 'coop', SHOP / 'tools'):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    cfg = yaml.safe_load((SHOP / 'sim_config.yaml').read_text(encoding='utf-8'))
    from shop_config import scene_path
    stage = Usd.Stage.Open(str(path or scene_path(cfg)))
    if runtime:
        import lift_setup
        import unified_env
        unified_env.setup_unified_scene(stage, {**cfg, 'robots': []})
        for eid, c in cfg['equipment'].items():
            if c.get('kind') == 'lift' and c.get('spawn'):
                lift_setup.spawn_lift(stage, eid, c['spawn'])
    return stage


def triangles(stage):
    """로봇을 뺀 충돌체마다 (월드 삼각형 (N, 3, 3), 볼록하게 채울지)."""
    cache = UsdGeom.XformCache()
    out = []
    unit = np.array([[x, y, z] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)])
    faces = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                      [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        if str(p.GetPath()).startswith('/World/robot') or not p.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is False:
            continue
        if p.IsA(UsdGeom.Mesh):
            m = UsdGeom.Mesh(p)
            pts = np.array(m.GetPointsAttr().Get() or [], float).reshape(-1, 3)
            idx, cnt = m.GetFaceVertexIndicesAttr().Get(), m.GetFaceVertexCountsAttr().Get()
            if not len(pts) or not cnt:
                continue
            tri, k = [], 0
            for n in cnt:
                tri += [(idx[k], idx[k + j], idx[k + j + 1]) for j in range(1, n - 1)]
                k += n
            tri = np.array(tri)
        else:
            ext = UsdGeom.Boundable(p).ComputeExtent(Usd.TimeCode.Default()) if p.IsA(UsdGeom.Boundable) else None
            if not ext:
                continue
            lo, hi = np.array(ext[0], float), np.array(ext[1], float)
            pts, tri = (lo + hi) / 2 + unit * (hi - lo), faces
        mat = np.array(cache.GetLocalToWorldTransform(p))
        pts = pts @ mat[:3, :3] + mat[3, :3]
        how = UsdPhysics.MeshCollisionAPI(p).GetApproximationAttr().Get() if p.HasAPI(UsdPhysics.MeshCollisionAPI) else None
        hull = not p.IsA(UsdGeom.Mesh) or how in ('convexHull', 'boundingCube', 'boundingSphere')
        out.append((str(p.GetPath()), pts[tri], hull))
    return out


def clip(poly, z, keep_above):
    """다각형을 수평면 z 로 자른다."""
    out = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        ia, ib = (a[2] >= z, b[2] >= z) if keep_above else (a[2] <= z, b[2] <= z)
        if ia:
            out.append(a)
        if ia != ib:
            out.append(a + (b - a) * (z - a[2]) / (b[2] - a[2]))
    return np.array(out)


def hull2d(xy):
    """평면 점들의 볼록 껍질 (monotone chain)."""
    pts = sorted(set(map(tuple, np.round(xy, 6))))
    if len(pts) < 3:
        return pts
    def half(seq):
        h = []
        for q in seq:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (q[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (q[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(q)
        return h[:-1]
    return half(pts) + half(pts[::-1])


def footprints(prims, band):
    """그 높이 띠에 닿는 충돌체의 바닥 투영 다각형 [(경로, [(x, y), ...])]."""
    out = []
    for path, tris, hull in prims:
        cut = []
        for t in tris[(tris[:, :, 2].max(1) >= band[0]) & (tris[:, :, 2].min(1) <= band[1])]:
            poly = clip(t, band[0], True)
            poly = clip(poly, band[1], False) if len(poly) else poly
            if len(poly):
                cut.append(poly[:, :2])
        if cut and hull:
            out.append((path, hull2d(np.concatenate(cut))))
        else:
            out += [(path, [tuple(q) for q in c]) for c in cut]
    return out


def occupied(prims, band):
    """막힌 격자 (행 0 = 위쪽 y)."""
    s = RES / SUB
    img = Image.new('1', (WIDTH * SUB, HEIGHT * SUB))
    d = ImageDraw.Draw(img)
    for _, poly in footprints(prims, band):
        xy = [((x - ORIGIN[0]) / s - .5, HEIGHT * SUB - (y - ORIGIN[1]) / s - .5) for x, y in poly]
        d.polygon(xy, fill=1, outline=1) if len(xy) > 2 else d.line(xy, fill=1)
    return np.array(img).reshape(HEIGHT, SUB, WIDTH, SUB).any((1, 3))


def regions(stage):
    """(건물 안 · 앞마당, 그 둘레 0.3 m 까지) 격자."""
    c = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    x = ORIGIN[0] + (np.arange(WIDTH) + .5) * RES
    y = (ORIGIN[1] + (np.arange(HEIGHT) + .5) * RES)[::-1, None]
    inside = np.zeros((HEIGHT, WIDTH), bool)
    near = inside.copy()
    for name, grow in (('Floor', .3), ('ExteriorApron', 0.)):
        r = c.ComputeWorldBound(stage.GetPrimAtPath(f'/World/{name}')).ComputeAlignedRange()
        a, b = r.GetMin(), r.GetMax()
        inside |= (x >= a[0]) & (x <= b[0]) & (y >= a[1]) & (y <= b[1])
        near |= (x >= a[0] - grow) & (x <= b[0] + grow) & (y >= a[1] - grow) & (y <= b[1] + grow)
    return inside, near


def build(stage):
    tris = triangles(stage)
    inside, near = regions(stage)
    laser, safety = (occupied(tris, BANDS[k]) for k in ('shop', 'shop_collision'))
    return {'shop': np.where(~near, 205, np.where(laser, 0, np.where(inside, 254, 205))).astype(np.uint8),
            'shop_collision': np.where(~near | safety | ~inside, 0, 254).astype(np.uint8)}


def read_pgm(path):
    return np.array(Image.open(path).convert('L'))


def compare(new, old):
    """막힌 칸끼리 겹치는 정도. 둘 다 2칸(10 cm) 넓혀 격자 반올림 차이는 무시한다."""
    from PIL import ImageFilter
    a, b = new < 100, old < 100
    grow = lambda m: np.array(Image.fromarray((m * 255).astype(np.uint8)).filter(ImageFilter.MaxFilter(5))) > 0
    return {'기존에만 막힘 (칸)': int((b & ~grow(a)).sum()), '장면에만 막힘 (칸)': int((a & ~grow(b)).sum())}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--usd')
    ap.add_argument('--compare', action='store_true')
    ap.add_argument('--maps', type=Path, default=MAPS)
    ap.add_argument('--write', type=Path)
    a = ap.parse_args()
    maps = build(load_stage(a.usd))
    bad = 0
    for k, m in maps.items():
        if a.compare:
            r = compare(m, read_pgm(a.maps / f'{k}.pgm'))
            bad += max(r.values()) > 40
            print(k, r)
        if a.write:
            a.write.mkdir(parents=True, exist_ok=True)
            (a.write / f'{k}.pgm').write_bytes(f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode() + m.tobytes())
            (a.write / f'{k}.yaml').write_text(
                f'image: {k}.pgm\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n', encoding='utf-8')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
