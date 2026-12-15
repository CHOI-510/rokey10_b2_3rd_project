"""3c 사전 점검: 구역 lane 을 지나는 최단 경로 중 출발 · 목적지가 모두 구역 밖인 쌍 찾기. 인자: kit 가 만든 graph 폴더."""
import heapq, math, sys
import yaml
d = sys.argv[1]
level = next(iter(yaml.safe_load(open(d + '/fake.graph.yaml'))['levels'].values()))
zones = yaml.safe_load(open(d + '/fake.zone_lanes.yaml'))
V, E = level['vertices'], [(l[0], l[1]) for l in level['lanes']]
def shortest(s):
    dist, prev, q = {s: 0}, {}, [(0, s)]
    while q:
        c, u = heapq.heappop(q)
        if c > dist[u]: continue
        for i, (a, b) in enumerate(E):
            if a == u and c + math.dist(V[a][:2], V[b][:2]) < dist.get(b, math.inf):
                dist[b] = c + math.dist(V[a][:2], V[b][:2]); prev[b] = (u, i); heapq.heappush(q, (dist[b], b))
    return dist, prev
print('vehicle_entrance lanes:', zones.get('vehicle_entrance', []))
for zone, closed in zones.items():
    outside = {x for i, e in enumerate(E) if i not in closed for x in e}
    only_inside = {x for i in closed for x in E[i]} - outside
    through = 0
    for s in set(range(len(V))) - only_inside:
        dist, prev = shortest(s)
        for t in set(dist) - only_inside - {s}:
            used, u = set(), t
            while u != s:
                u, i = prev[u]; used.add(i)
            through += bool(used & set(closed))
    print(zone, 'closed', closed, 'through_pairs', through)
