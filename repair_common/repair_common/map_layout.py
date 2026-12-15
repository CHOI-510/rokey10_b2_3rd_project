"""화면용 정비소 지도 (관리자 GUI · 작업자 웹 공용 · numpy/scipy 없이).

locations.yaml(장소 · 구역) + rmf_topology.yaml(경유점 · lane) → 그리기 쉬운 dict.
닫힌 lane 은 rmf_graph.zone_lane_map 과 같은 규칙(끝점이 구역 places · 선분이 rect 와 만남)으로 미리 계산해
status.zone_locks("구역=보유자") 의 구역 이름만으로 화면이 바로 찾을 수 있게 한다.
"""
from .config_loader import _load as load_config

KIND_ORDER = ('charge', 'tray', 'wait', 'park', 'refuge', 'stage', 'transit', 'place')


def _hits_rect(a, b, rect):
    """선분 a–b 가 축 정렬 사각형 [x0, y0, x1, y1] 과 만나는지 (rmf_graph._segment_hits_rect 와 같은 식)."""
    x0, y0, x1, y1 = rect
    xmin, xmax, ymin, ymax = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
    dx, dy = b[0] - a[0], b[1] - a[1]
    lo, hi = 0.0, 1.0
    for p, q in ((-dx, a[0] - xmin), (dx, xmax - a[0]), (-dy, a[1] - ymin), (dy, ymax - a[1])):
        if p == 0:
            if q < 0:
                return False
            continue
        t = q / p
        if p < 0:
            lo = max(lo, t)
        else:
            hi = min(hi, t)
        if lo > hi:
            return False
    return True


def _kind(name, waits, parks):
    if name.startswith('charge'):
        return 'charge'
    if name in parks:
        return 'park'
    if name in waits or name.endswith('_wait'):
        return 'wait'
    if name.startswith('refuge'):
        return 'refuge'
    if 'stage' in name or name.endswith(('_bonnet', '_pour')):
        return 'stage'
    if name.endswith('_tray'):
        return 'tray'
    return 'place'


def build(locs=None, topology=None) -> dict:
    """→ {points: {이름: [x, y]}, kind: {이름: 종류}, edges: [[a, b]], oneway: [edge index (a → b 만)],
          zones: {이름: {label, rect}},
          zone_edges: {구역: [edge index]}, bounds: [xmin, ymin, xmax, ymax]}"""
    locs = locs if locs is not None else load_config('locations.yaml')
    topology = topology if topology is not None else load_config('rmf_topology.yaml')
    places = locs.get('locations') or {}
    waits = {p.get('wait') for p in places.values() if p.get('wait')}
    parks = {p for w in (locs.get('workplaces') or {}).values() for p in (w.get('park') or [])}
    points = {n: [float(p['x']), float(p['y'])] for n, p in places.items()}
    kind = {n: _kind(n, waits, parks) for n in points}
    for n, xy in (topology.get('transit') or {}).items():
        points[n] = [float(xy[0]), float(xy[1])]
        kind[n] = 'transit'
    links = [link for link in topology.get('links') or [] if link[0] in points and link[1] in points]
    edges = [[str(link[0]), str(link[1])] for link in links]
    oneway = [k for k, link in enumerate(links) if 'oneway' in link[2:]]     # a → b 만 (화살표)
    zones, zone_edges = {}, {}
    for z, c in (locs.get('zones') or {}).items():
        c = c or {}
        rect = c.get('rect') if c.get('rect') and len(c.get('rect')) == 4 else None
        zones[z] = {'label': c.get('label', z), 'rect': rect}
        pl = set(c.get('places') or [])
        hit = [k for k, (a, b) in enumerate(edges)
               if {a, b} & pl or (rect and _hits_rect(points[a], points[b], rect))]
        if hit:
            zone_edges[z] = hit
    xs = [p[0] for p in points.values()] + [v for z in zones.values() if z['rect'] for v in z['rect'][0::2]]
    ys = [p[1] for p in points.values()] + [v for z in zones.values() if z['rect'] for v in z['rect'][1::2]]
    bounds = [min(xs), min(ys), max(xs), max(ys)] if xs else [0.0, 0.0, 1.0, 1.0]
    return {'points': points, 'kind': kind, 'edges': edges, 'oneway': oneway, 'zones': zones,
            'zone_edges': zone_edges, 'bounds': bounds}


def locked(zone_locks) -> dict:
    """status.zone_locks ["구역=보유자"] → {구역: 보유자}."""
    out = {}
    for s in zone_locks or []:
        z, _, h = str(s).partition('=')
        if z:
            out[z] = h
    return out


def closed_edges(layout, zone_locks) -> set:
    """지금 잠긴 구역에 걸린 lane(edge index) 집합 → 화면에서 빨간 점선."""
    return {k for z in locked(zone_locks) for k in layout['zone_edges'].get(z, [])}
