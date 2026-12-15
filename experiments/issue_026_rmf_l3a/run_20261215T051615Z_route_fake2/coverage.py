"""차량 경로선 ± (차폭/2 + 0.25 m = 1.28 m) 안의 lane 구간을 vehicle_route rect 가 덮는지. 인자: graph 폴더."""
import math, sys, yaml
L = next(iter(yaml.safe_load(open(sys.argv[1] + '/live.graph.yaml'))['levels'].values()))
V = L['vertices']; E = [(l[0], l[1]) for l in L['lanes']]
BAND = 2.06 / 2 + 0.25
def line(a, b, s=0.01):
    n = max(1, int(math.dist(a, b) / s)); return [(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(n+1)]
def route(turn_x, dock_x):   # equipment_link.py: Outside → Entrance → Inside → Turn → 반경 5 m 호 → PreLift → dock
    arc = [(turn_x + 5*math.cos(t), 2 + 5*math.sin(t)) for t in [-math.pi/2 - math.pi/2*i/200 for i in range(201)]]
    pts = line((24, -3), (turn_x, -3), 0.05) + arc + line((dock_x, 2), (dock_x, 7.04), 0.05)
    return pts
for name, turn_x, dock_x, r in (('lift_1', 3.0, -2.0, (-3.8, -4.3, 0.0, 0.0)), ('lift_2', 14.0, 9.0, (8.0, -0.5, 11.0, 0.5))):
    path = route(turn_x, dock_x); seen = set()
    near = lambda q: min((q[0]-p[0])**2 + (q[1]-p[1])**2 for p in path) <= BAND**2
    print(f'== {name} rect {list(r)} · 경로선 ±{BAND:.2f} m')
    for i, (a, b) in enumerate(E):
        if frozenset((a, b)) in seen: continue
        seen.add(frozenset((a, b)))
        pa, pb = V[a][:2], V[b][:2]
        q = [p for p in line(pa, pb) if near(p)]
        inside = [p for p in q if r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3]]
        hit = any(r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3] for p in line(pa, pb))
        if not q and not hit: continue
        if q:
            xs, ys = [p[0] for p in q], [p[1] for p in q]
            print(f'lane {i:2d}: band 안 x {min(xs):.2f}..{max(xs):.2f} y {min(ys):.2f}..{max(ys):.2f} · 그중 rect 안 {100*len(inside)/len(q):.0f}% · lane 닫힘 {"O" if hit else "X"}')
        else:
            print(f'lane {i:2d}: band 밖 · rect 에 걸려 닫힘')
