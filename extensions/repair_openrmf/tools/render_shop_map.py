#!/usr/bin/env python3
"""README 지도 그림 · docs/readme_assets/shop_map.png 를 저장소 설정에서 다시 그린다.

  python3 tools/docs/render_shop_map.py      # 저장소 루트에서 · matplotlib · Noto Sans CJK 필요
배경 = robotics/repair_navigation/maps/shop_collision (RMF · Nav2 충돌 지도) · 점 · 선 = locations.yaml · rmf_topology.yaml
구조물 · 차량 경로 · 범퍼 운반 경로 = Isaac 장면 USD 와 sim_config.yaml 에서 읽는다 (usd-core 필요).
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib import font_manager as fm  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle  # noqa: E402
from PIL import Image  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
SCENE_FIXTURES = (      # (장면 prim, 이름, 종류) · 위치는 장면에서 읽는다
    ('PartsRack', '판매대', 'shelf'), ('LargeWarehouse', '부품창고', 'shelf'), ('ToolTable', '공구정리대', 'table'),
    ('Toolboxes/ToolBox_A1', 'A1', 'box'), ('Toolboxes/ToolBox_A2', 'A2', 'box'),
    ('Toolboxes/ToolBox_B1', 'B1', 'box'), ('Toolboxes/ToolBox_B2', 'B2', 'box'),
    ('BumperStations/LargeSmallShelf/RearBumper', '', 'bumper'),
    ('BumperStations/LargeSmallShelf/RearBumper_copy_yminus1_2', '', 'bumper'),
    ('BumperStations/LargeSmallShelf/RearBumper_copy_yminus2_4', '맨 앞 범퍼 (운반)', 'bumper'),
    ('BumperStations/WallTop', '공용 범퍼 거치대', 'bumper'),
    ('Station1/LiftBase', '리프트 1', 'lift'), ('Car1', '차 1', 'car'), ('Station2/LiftBase', '리프트 2', 'lift'), ('Car2', '차 2', 'car'),
    ('Tray1', '작업대 1', 'tray'), ('Tray2', '작업대 2', 'tray'), ('Worker1', '작업자', 'worker'), ('Worker2', '작업자', 'worker'),
    ('ScrapStorage', '쓰레기통', 'bin'), ('ChargingArea', '충전 구역', 'charge'),
)


def scene_data():
    """장면 USD · sim_config 에서 구조물 사각형 · 차량 경로점 · 범퍼 운반 경로를 읽는다."""
    from pxr import Usd, UsdGeom
    shop = ROOT / 'isaacpjt/repair_shop'
    cfg = yaml.safe_load((shop / 'sim_config.yaml').read_text(encoding='utf-8'))
    sys.path.insert(0, str(shop))
    from shop_config import scene_path
    stage = Usd.Stage.Open(str(scene_path(cfg)))
    boxes, xf = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']), UsdGeom.XformCache()
    fixtures = []
    for prim, label, kind in SCENE_FIXTURES:
        r = boxes.ComputeWorldBound(stage.GetPrimAtPath(f'/World/{prim}')).ComputeAlignedRange()
        fixtures.append({'label': label, 'kind': kind, 'rect': [*list(r.GetMin())[:2], *list(r.GetMax())[:2]]})

    def at(path):
        return list(xf.GetLocalToWorldTransform(stage.GetPrimAtPath(path)).ExtractTranslation())[:2]
    routes = '/World/VehicleRoutes/'
    vehicle = {k: at(routes + v) for k, v in (('outside', 'Outside'), ('entrance', 'Entrance'), ('inside', 'Inside'))}
    vehicle['lifts'] = [{'turn': at(f'{routes}Turn{i}'), 'prelift': at(f'{routes}PreLift{i}'),
                         'dock': at(f'/World/Station{i}/VehicleDock')} for i in (1, 2)]
    b = cfg['unified_env']['bumper_transport']
    (px, py), (cx, cy), (rx, ry) = b['pickup_stand']['xy'], b['corridor_xy'], b['receiving_stands']['lift_1_tray']['xy']
    return fixtures, vehicle, [[px, py - .62], [px, py - 1.57], [cx, cy], [rx, cy], [rx, ry - .62]]


COLORS = {'shelf': '#d9c49a', 'bumper': '#f3b38a', 'table': '#c9d3df', 'box': '#7b8ea8', 'lift': '#d7dde6', 'car': '#9fb4cf',
          'tray': '#8fd1a8', 'worker': '#f0c419', 'bin': '#b9a7a0', 'charge': '#bfe6cf'}


def main():
    for f in fm.findSystemFonts():
        if 'NotoSansCJK-Regular' in f:
            fm.fontManager.addfont(f)
            plt.rcParams['font.family'] = fm.FontProperties(fname=f).get_name()
    cfg = ROOT / 'repair_common/config'
    locs = yaml.safe_load((cfg / 'locations.yaml').read_text())['locations']
    topo = yaml.safe_load((ROOT / 'extensions/repair_openrmf/config/rmf_topology.yaml').read_text())
    meta = yaml.safe_load((ROOT / 'robotics/repair_navigation/maps/shop_collision.yaml').read_text())
    img = np.array(Image.open(ROOT / 'robotics/repair_navigation/maps' / meta['image']).convert('L'))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = img.shape
    rgb = np.zeros((h, w, 3))
    rgb[:] = (0.93, 0.94, 0.95)
    rgb[img > 250] = (1, 1, 1)
    rgb[img < 100] = (0.25, 0.29, 0.35)
    fig, ax = plt.subplots(figsize=(16, 9), dpi=110)
    ax.imshow(rgb, extent=[ox, ox + w * res, oy, oy + h * res], origin='upper', zorder=0)
    fixtures, vehicle, bumper = scene_data()
    for f in fixtures:
        a, b, c, d = f['rect']
        ax.add_patch(Rectangle((a, b), c - a, d - b, fc=COLORS[f['kind']], ec='#555', lw=0.8,
                               ls='--' if f.get('dash') else '-', alpha=0.85, zorder=1))
        if f['kind'] not in ('worker', 'box', 'charge'):
            top = d > 6.6
            ax.text((a + c) / 2, (b + d) / 2 if top else d + 0.18, f['label'].split(' (')[0], ha='center',
                    va='center' if top else 'bottom', fontsize=8.5, color='#3d2f12', zorder=5)
    for lift in vehicle['lifts']:
        cx, cy = lift['turn'][0], lift['prelift'][1]
        r = lift['prelift'][1] - lift['turn'][1]
        arc = [(cx + r * math.cos(-math.pi / 2 - math.pi / 2 * i / 24), cy + r * math.sin(-math.pi / 2 - math.pi / 2 * i / 24))
               for i in range(1, 25)]
        xs, ys = zip(*[vehicle['outside'], vehicle['entrance'], vehicle['inside'], lift['turn'], *arc, lift['dock']])
        ax.plot(xs, ys, color='#e8762c', lw=22, alpha=0.12, solid_capstyle='round', zorder=1.5)
        ax.plot(xs, ys, color='#c85a14', lw=1.4, ls='--', zorder=2)
    ax.text(19.0, -2.4, '차량 입출고 →', color='#c85a14', fontsize=10, weight='bold')
    xs, ys = zip(*bumper)
    ax.plot(xs, ys, color='#c23a8c', lw=1.6, ls=':', zorder=2)
    pos = {**{k: (v['x'], v['y']) for k, v in locs.items()}, **{k: tuple(v) for k, v in topo['transit'].items()}}
    for link in topo['links']:
        a, b = pos[link[0]], pos[link[1]]
        one = len(link) > 2
        ax.plot([a[0], b[0]], [a[1], b[1]], color='#2563b8' if one else '#8f9bab', lw=2.2 if one else 1.2, zorder=3)
        if one and math.dist(a, b) > 1.0:
            m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            d = ((b[0] - a[0]) / math.dist(a, b) * 0.3, (b[1] - a[1]) / math.dist(a, b) * 0.3)
            ax.add_patch(FancyArrowPatch((m[0] - d[0], m[1] - d[1]), (m[0] + d[0], m[1] + d[1]), arrowstyle='-|>',
                                         mutation_scale=12, color='#2563b8', zorder=4))
    for name, (x, y) in pos.items():
        if name in topo['transit']:
            ax.plot(x, y, 'o', ms=2.5, color='#8f9bab', zorder=4)
    for name, v in locs.items():
        col = '#c47a08' if v.get('status') == 'provisional' else '#1f8a4c'
        ax.add_patch(Circle((v['x'], v['y']), 0.16, fc=col, ec='white', lw=1, zorder=6))
        ax.plot([v['x'], v['x'] + 0.45 * math.cos(v['yaw'])], [v['y'], v['y'] + 0.45 * math.sin(v['yaw'])], color=col, lw=1.8, zorder=6)
        ax.text(v['x'] + 0.22, v['y'] + 0.22, name, fontsize=7, color='#18202b', zorder=7)
    ax.set_xlim(-10.8, 24.5)
    ax.set_ylim(-9.8, 7.8)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m) · map frame')
    ax.set_ylabel('y (m)')
    ax.grid(alpha=0.15)
    ax.legend(handles=[Line2D([], [], color='#2563b8', lw=2.2, label='RMF 일방통행 차선 (우측통행 2차선)'),
                       Line2D([], [], color='#8f9bab', lw=1.2, label='양방향 진입로 · 사다리'),
                       Line2D([], [], color='#c85a14', ls='--', label='차량 경로 (후진 입고 · 전진 출고)'),
                       Line2D([], [], color='#c23a8c', ls=':', label='협동 범퍼 운반'),
                       Line2D([], [], marker='o', ls='', color='#1f8a4c', label='정차 지점'),
                       Line2D([], [], marker='o', ls='', color='#c47a08', label='정차 지점 (추정 · provisional)')],
              loc='lower right', fontsize=8.5, framealpha=0.95)
    ax.set_title('정비소 지도 · 로봇 정차 지점 · RMF 도로망 (shop_collision, 5 cm)', fontsize=13)
    fig.tight_layout()
    out = ROOT / 'docs/readme_assets/shop_map.png'
    fig.savefig(out)
    print(out)


if __name__ == '__main__':
    main()
