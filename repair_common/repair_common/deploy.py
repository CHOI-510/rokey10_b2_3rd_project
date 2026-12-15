"""실행 배치(deploy.yaml) 해석 · 검사 · ROS 없이 쓰는 순수 함수 (up.launch.py · 테스트)."""
import socket

from .config_loader import _load

ROLES = ('sim', 'nav', 'arm', 'vision', 'control')
SINGLE = ('sim', 'vision', 'control')       # 배치 안에서 PC 한 대만


def load():
    return _load('deploy.yaml')


def check(layout_name, robots, cfg=None):
    """배치가 말이 되는지 → 문제 목록 (빈 목록 = OK). robots = 이번에 띄울 로봇."""
    cfg = cfg or load()
    layout = (cfg.get('layouts') or {}).get(layout_name)
    if not layout:
        return [f'배치 없음: {layout_name} (있는 것: {", ".join(cfg.get("layouts") or {})})']
    errs = []
    owners = {r: [] for r in ROLES}
    per_robot = {k: {r: [] for r in robots} for k in ('nav', 'arm')}
    for host, spec in layout.items():
        roles = list((spec or {}).get('roles') or [])
        bad = [r for r in roles if r not in ROLES]
        if bad:
            errs.append(f'{host}: 모르는 역할 {bad}')
        for r in roles:
            owners.setdefault(r, []).append(host)
        mine = (spec or {}).get('robots')
        for k in ('nav', 'arm'):
            if k in roles:
                for rid in (robots if mine is None else [x for x in mine if x in robots]):
                    per_robot[k][rid].append(host)
    for r in SINGLE:
        if len(owners[r]) > 1:
            errs.append(f'{r} 는 PC 한 대만: {owners[r]}')
        if not owners[r]:
            errs.append(f'{r} 를 맡은 PC 없음')
    for k in ('nav', 'arm'):
        for rid, hosts in per_robot[k].items():
            if len(hosts) != 1:
                errs.append(f'{rid} {k} 담당 PC 가 {len(hosts)}대: {hosts or "없음"}')
    return errs


def local_ips():
    ips = {'127.0.0.1'}
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('10.10.0.254', 1))             # 패킷은 안 나간다 · 유선 경로의 내 주소만 본다
            ips.add(s.getsockname()[0])
    except OSError:
        pass
    return ips


def guess_host(layout_name, cfg=None, ips=None):
    """host:= 를 비웠을 때 · 이 배치의 PC 중 IP 가 맞는 것 (하나일 때만)."""
    cfg = cfg or load()
    layout = (cfg.get('layouts') or {}).get(layout_name) or {}
    ips = local_ips() if ips is None else set(ips)
    hit = [h for h in layout if (cfg.get('hosts') or {}).get(h) in ips]
    if len(layout) == 1:
        return next(iter(layout))
    return hit[0] if len(hit) == 1 else ''


def plan(layout_name, host, robots, cfg=None):
    """이 PC 가 켤 것 → {'roles': [...], 'robots': [...]} · 배치 오류면 ValueError."""
    cfg = cfg or load()
    errs = check(layout_name, robots, cfg)
    if errs:
        raise ValueError('배치 오류 · ' + ' / '.join(errs))
    layout = cfg['layouts'][layout_name]
    if host not in layout:
        raise ValueError(f'{layout_name} 배치에 없는 PC: {host} (있는 것: {", ".join(layout)})')
    spec = layout[host] or {}
    mine = spec.get('robots')
    return {'roles': [r for r in ROLES if r in (spec.get('roles') or [])],
            'robots': list(robots) if mine is None else [r for r in mine if r in robots]}
