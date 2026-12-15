#!/usr/bin/env python3
"""README 지도 그림 · docs/readme_assets/shop_map.png 를 저장소 설정에서 다시 그린다.

  python3 tools/docs/render_shop_map.py      # 저장소 루트에서 · matplotlib · Noto Sans CJK 필요
배경 = repair_navigation/maps/shop_collision (RMF · Nav2 충돌 지도) · 점 · 선 = locations.yaml · rmf_topology.yaml
구조물 사각형 · 차량 경로점은 Isaac 장면(USD · sim_config) 에서 옮겨 적은 값 (12/15 #85 장면 기준).
"""
import json
import math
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

ROOT = Path(__file__).resolve().parents[2]
FIXTURES = json.loads('[{"label": "판매대 (PartsRack)", "rect": [10.3, -9.0, 14.3, -8.58], "kind": "shelf"}, {"label": "부품창고 (LargeWarehouse)", "rect": [-10.0, 0.15, -9.48, 9.85], "kind": "shelf"}, {"label": "범퍼 보관대", "rect": [-7.6, 8.2, -6.0, 8.8], "kind": "bumper"}, {"label": "공용 범퍼 거치대 (#74 수령대 자리)", "rect": [3.6, 5.3, 5.0, 5.9], "kind": "bumper", "dash": true}, {"label": "공구정리대 1 · 2 (ToolTable)", "rect": [1.23, -9.0, 10.13, -7.8], "kind": "table"}, {"label": "A1", "rect": [4.07, -8.55, 4.39, -8.25], "kind": "box"}, {"label": "A2", "rect": [5.02, -8.55, 5.34, -8.25], "kind": "box"}, {"label": "B1", "rect": [6.02, -8.55, 6.34, -8.25], "kind": "box"}, {"label": "B2", "rect": [6.97, -8.55, 7.29, -8.25], "kind": "box"}, {"label": "정리대 2 박스 A2 B2 (장면에 아직 없음)", "rect": [8.1, -8.55, 9.9, -8.25], "kind": "box", "dash": true}, {"label": "리프트 1", "rect": [-3.9, 3.7, -0.1, 9.3], "kind": "lift"}, {"label": "차 1", "rect": [-3.05, 4.1, -0.95, 8.9], "kind": "car"}, {"label": "리프트 2", "rect": [7.1, 3.7, 10.9, 9.3], "kind": "lift"}, {"label": "차 2", "rect": [7.95, 4.1, 10.05, 8.9], "kind": "car"}, {"label": "작업대 1", "rect": [0.9, 5.2, 2.1, 6.0], "kind": "tray"}, {"label": "작업대 2", "rect": [11.9, 5.2, 13.1, 6.0], "kind": "tray"}, {"label": "작업자", "rect": [1.2, 7.2, 1.4, 7.6], "kind": "worker"}, {"label": "작업자", "rect": [12.2, 7.2, 12.4, 7.6], "kind": "worker"}, {"label": "쓰레기통 (ScrapStorage)", "rect": [15.0, 8.0, 18.0, 10.0], "kind": "bin"}, {"label": "충전 구역 (장면 표시)", "rect": [-9.0, -6.6, -0.2, -5.4], "kind": "charge", "dash": true}]')
VEHICLE = json.loads('{"outside": [24, -3], "entrance": [20, -3], "inside": [17, -3], "lifts": [{"name": "\\uc815\\ube44\\uad6c\\uc5ed 1", "turn": [3, -3], "prelift": [-2, 2], "dock": [-2, 6.54]}, {"name": "\\uc815\\ube44\\uad6c\\uc5ed 2", "turn": [14, -3], "prelift": [9, 2], "dock": [9, 6.54]}], "half": 1.05, "margin": 0.25}')
BUMPER = json.loads('{"center": [[-6.8, 6.3], [-6.8, -3.0], [4.3, -3.0], [4.3, 3.4]], "off": 1.24, "label": "협동 범퍼 운반 (2대가 들고 옆걸음 · 보관대 → 공용 거치대)"}')
COLORS = {'shelf': '#d9c49a', 'bumper': '#f3b38a', 'table': '#c9d3df', 'box': '#7b8ea8', 'lift': '#d7dde6', 'car': '#9fb4cf',
          'tray': '#8fd1a8', 'worker': '#f0c419', 'bin': '#b9a7a0', 'charge': '#bfe6cf'}


def main():
    for f in fm.findSystemFonts():
        if 'NotoSansCJK-Regular' in f:
            fm.fontManager.addfont(f)
            plt.rcParams['font.family'] = fm.FontProperties(fname=f).get_name()
    cfg = ROOT / 'repair_common/config'
    locs = yaml.safe_load((cfg / 'locations.yaml').read_text())['locations']
    topo = yaml.safe_load((cfg / 'rmf_topology.yaml').read_text())
    meta = yaml.safe_load((ROOT / 'repair_navigation/maps/shop_collision.yaml').read_text())
    img = np.array(Image.open(ROOT / 'repair_navigation/maps' / meta['image']).convert('L'))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = img.shape
    rgb = np.zeros((h, w, 3))
    rgb[:] = (0.93, 0.94, 0.95)
    rgb[img > 250] = (1, 1, 1)
    rgb[img < 100] = (0.25, 0.29, 0.35)
    fig, ax = plt.subplots(figsize=(16, 10), dpi=110)
    ax.imshow(rgb, extent=[ox, ox + w * res, oy, oy + h * res], origin='upper', zorder=0)
    for f in FIXTURES:
        a, b, c, d = f['rect']
        ax.add_patch(Rectangle((a, b), c - a, d - b, fc=COLORS[f['kind']], ec='#555', lw=0.8,
                               ls='--' if f.get('dash') else '-', alpha=0.85, zorder=1))
        if f['kind'] not in ('worker', 'box', 'charge'):
            top = d > 9.6
            ax.text((a + c) / 2, (b + d) / 2 if top else d + 0.18, f['label'].split(' (')[0], ha='center',
                    va='center' if top else 'bottom', fontsize=8.5, color='#3d2f12', zorder=5)
    for lift in VEHICLE['lifts']:
        cx, cy = lift['turn'][0], lift['prelift'][1]
        r = lift['prelift'][1] - lift['turn'][1]
        arc = [(cx + r * math.cos(-math.pi / 2 - math.pi / 2 * i / 24), cy + r * math.sin(-math.pi / 2 - math.pi / 2 * i / 24))
               for i in range(1, 25)]
        xs, ys = zip(*[VEHICLE['outside'], VEHICLE['entrance'], VEHICLE['inside'], lift['turn'], *arc, lift['dock']])
        ax.plot(xs, ys, color='#e8762c', lw=22, alpha=0.12, solid_capstyle='round', zorder=1.5)
        ax.plot(xs, ys, color='#c85a14', lw=1.4, ls='--', zorder=2)
    ax.text(19.0, -2.4, '차량 입출고 →', color='#c85a14', fontsize=10, weight='bold')
    xs, ys = zip(*BUMPER['center'])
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
    ax.set_ylim(-9.8, 10.8)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m) · map frame')
    ax.set_ylabel('y (m)')
    ax.grid(alpha=0.15)
    ax.legend(handles=[Line2D([], [], color='#2563b8', lw=2.2, label='RMF 일방통행 차선 (우측통행 2차선)'),
                       Line2D([], [], color='#8f9bab', lw=1.2, label='양방향 진입로 · 사다리'),
                       Line2D([], [], color='#c85a14', ls='--', label='차량 입고 (출고 = 후진)'),
                       Line2D([], [], color='#c23a8c', ls=':', label='협동 범퍼 운반'),
                       Line2D([], [], marker='o', ls='', color='#1f8a4c', label='정차 지점 (#85 실측)'),
                       Line2D([], [], marker='o', ls='', color='#c47a08', label='정차 지점 (추정 · provisional)')],
              loc='lower right', fontsize=8.5, framealpha=0.95)
    ax.set_title('정비소 지도 · 로봇 정차 지점 · RMF 도로망 (shop_collision, 5 cm)', fontsize=13)
    fig.tight_layout()
    out = ROOT / 'docs/readme_assets/shop_map.png'
    fig.savefig(out)
    print(out)


if __name__ == '__main__':
    main()
