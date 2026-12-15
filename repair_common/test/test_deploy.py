import pytest

from repair_common import deploy


ROBOTS = ['robot1', 'robot2', 'robot3']


def test_all_layouts_cover_three_robots_once():
    cfg = deploy.load()
    for name in cfg['layouts']:
        if name == 'three_split':
            continue
        assert deploy.check(name, ROBOTS) == [], name
    assert cfg['default_layout'] in cfg['layouts']


def test_three_split_needs_six_robots_and_splits_them():
    six = [f'robot{i}' for i in range(1, 7)]
    assert deploy.check('three_split', six) == []
    assert deploy.plan('three_split', 'gpu_b', six)['robots'] == ['robot4', 'robot5', 'robot6']
    assert deploy.plan('three_split', 'gpu_a', ROBOTS)['robots'] == ROBOTS   # 3대만 띄우면 B 는 주행 0대
    assert deploy.plan('three_split', 'gpu_b', ROBOTS)['robots'] == []


def test_plan_roles_per_host():
    assert deploy.plan('three', 'gpu_b', ROBOTS) == {'roles': ['vision'], 'robots': ROBOTS}
    assert deploy.plan('two', 'ops', ROBOTS)['roles'] == ['control']
    assert deploy.plan('solo', 'gpu_a', ROBOTS)['roles'] == list(deploy.ROLES)


def test_bad_layouts_are_named():
    cfg = {'layouts': {'x': {'a': {'roles': ['sim', 'nav', 'arm', 'vision', 'control']},
                             'b': {'roles': ['nav', 'gpu']}}}}
    errs = deploy.check('x', ROBOTS, cfg)
    assert any('모르는 역할' in e for e in errs) and any('robot1 nav' in e for e in errs)
    assert deploy.check('nope', ROBOTS, cfg)[0].startswith('배치 없음')
    with pytest.raises(ValueError, match='없는 PC'):
        deploy.plan('two', 'gpu_b', ROBOTS)


def test_guess_host_by_ip():
    assert deploy.guess_host('three', ips={'10.10.0.2'}) == 'gpu_b'
    assert deploy.guess_host('three', ips={'192.168.0.9'}) == ''
    assert deploy.guess_host('solo', ips=set()) == 'gpu_a'
