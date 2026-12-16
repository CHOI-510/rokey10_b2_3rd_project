#!/usr/bin/env python3
"""통합 USD 의 복사본을 만들어 robot1 그리퍼(2F-140) 주 관절 게인만 NVIDIA 공식 값으로 바꾼다.

  python3 make_gripper_gain_usd.py                       # 기본: assets/<원본>_gripper_gain.usd 생성 + 검증
  python3 make_gripper_gain_usd.py --profile official   # 공식 force + mimic 2500 복사본 (…_gripper_official.usd)
  python3 make_gripper_gain_usd.py --check-only          # 이미 만든 복사본만 원본과 비교
  python3 make_gripper_gain_usd.py --src A.usd --dst B.usd

- 원본은 읽기만 한다 (sha256 을 작업 전후로 비교해 바뀌지 않았음을 확인).
- 복사본에서 바꾸는 값은 /World/robot1/joints/gripper_finger_joint 의
    drive:angular:physics:stiffness = 37.51957   (원본 625)
    drive:angular:physics:damping   = 0.00125    (원본 0)
  maxForce(1000) · drive type(acceleration) · UR10e · 나머지 prim/속성은 그대로 둔다.
- --profile official: 위 두 값 + drive:angular:physics:type = force + 5개 mimic 관절 physxMimicJoint:rotX:naturalFrequency = 2500
  (NVIDIA 5.1 공식 ur_gripper.usd 의 2F-140 설정과 같은 값 · dampingRatio 0.005 는 이미 같음). 원본에서 새로 만든다.
- 값 출처: NVIDIA Isaac Sim 5.1 공식 튜토리얼 (Import and Assemble a Manipulator · UR10e + Robotiq 2F-140)
- 검증: 두 스테이지를 열어 모든 prim 의 모든 속성·메타데이터를 비교 → 위 두 속성 외 차이가 있으면 실패 (종료코드 1).

필요: pxr (pip install usd-core, 또는 Isaac 의 omni.usd.libs). Isaac 을 띄울 필요 없음.
"""
import argparse
import hashlib
import os
import shutil
import sys

from pxr import Usd

HERE = os.path.dirname(os.path.abspath(__file__))
import sys
sys.path.insert(0, os.path.dirname(HERE))
from shop_config import asset_path

ASSETS = str(asset_path('repair_shop').parent)
DEFAULT_SRC = os.path.join(ASSETS, 'environment_setting_robot1_nav_05.usd')
DEFAULT_DST = os.path.join(ASSETS, 'environment_setting_robot1_nav_05_gripper_gain.usd')
OFFICIAL_DST = os.path.join(ASSETS, 'environment_setting_robot1_nav_05_gripper_official.usd')

JOINT = '/World/robot1/joints/gripper_finger_joint'
CHANGES = {
    'drive:angular:physics:stiffness': 37.51957,
    'drive:angular:physics:damping': 0.00125,
}
MIMIC_ATTR = 'physxMimicJoint:rotX:naturalFrequency'
MIMIC_JOINTS = ['gripper_left_inner_finger_joint', 'gripper_left_inner_knuckle_joint', 'gripper_right_inner_knuckle_joint',
                'gripper_right_outer_knuckle_joint', 'gripper_right_inner_finger_joint']
OFFICIAL_CHANGES = {**CHANGES, 'drive:angular:physics:type': 'force'}
OFFICIAL_MIMIC_FREQ = 2500.0


def planned(profile):
    """프로필이 바꿀 {(prim경로, 속성): 값}."""
    ch = {(JOINT, k): v for k, v in (OFFICIAL_CHANGES if profile == 'official' else CHANGES).items()}
    if profile == 'official':
        ch.update({(f'/World/robot1/joints/{j}', MIMIC_ATTR): OFFICIAL_MIMIC_FREQ for j in MIMIC_JOINTS})
    return ch


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def snapshot(path):
    """{(prim경로, 속성이름): 값} · {prim경로: (타입, 적용스키마, active)} 로 펼친 비교용 스냅샷."""
    stage = Usd.Stage.Open(path)
    attrs, prims = {}, {}
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        p = str(prim.GetPath())
        prims[p] = (str(prim.GetTypeName()), tuple(prim.GetAppliedSchemas()), prim.IsActive())
        for a in prim.GetAttributes():
            attrs[(p, a.GetName())] = (repr(a.Get()), repr(a.GetMetadata('customData') or ''), a.IsAuthored())
        for r in prim.GetRelationships():
            attrs[(p, r.GetName())] = (repr(sorted(map(str, r.GetTargets()))), '', r.IsAuthored())
    return attrs, prims


def diff(src, dst):
    a_attrs, a_prims = snapshot(src)
    b_attrs, b_prims = snapshot(dst)
    out = []
    for k in sorted(set(a_prims) | set(b_prims)):
        if a_prims.get(k) != b_prims.get(k):
            out.append(('prim', k, a_prims.get(k), b_prims.get(k)))
    for k in sorted(set(a_attrs) | set(b_attrs)):
        if a_attrs.get(k) != b_attrs.get(k):
            out.append(('attr', k, a_attrs.get(k), b_attrs.get(k)))
    return out, len(a_prims), len(a_attrs)


def expected_diff_ok(changes, profile='gain'):
    want = set(planned(profile))
    got = {c[1] for c in changes if c[0] == 'attr'}
    other = [c for c in changes if c[0] != 'attr']
    return got == want and not other, got - want, want - got, other


def make_copy(src, dst, profile='gain'):
    shutil.copyfile(src, dst)
    stage = Usd.Stage.Open(dst)
    for (path, name), value in planned(profile).items():
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            raise SystemExit(f'!! 관절 prim 이 없습니다: {path}')
        attr = prim.GetAttribute(name)
        if not attr.IsValid():
            raise SystemExit(f'!! 속성이 없습니다: {path}.{name}')
        attr.Set(value)
    stage.GetRootLayer().Save()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--src', default=DEFAULT_SRC)
    ap.add_argument('--dst', default=None)
    ap.add_argument('--profile', choices=['gain', 'official'], default='gain',
                    help='gain = stiffness · damping 만 (기본) · official = + drive type force + mimic 2500')
    ap.add_argument('--check-only', action='store_true', help='복사본을 새로 만들지 않고 비교만')
    ap.add_argument('--force', action='store_true', help='복사본이 이미 있어도 덮어씀')
    args = ap.parse_args()
    src = os.path.abspath(args.src)
    dst = os.path.abspath(args.dst or (OFFICIAL_DST if args.profile == 'official' else DEFAULT_DST))
    if src == dst:
        raise SystemExit('!! 원본과 복사본 경로가 같습니다')

    before = sha256(src)
    if not args.check_only:
        if os.path.exists(dst) and not args.force:
            raise SystemExit(f'!! 복사본이 이미 있습니다 (덮어쓰려면 --force): {dst}')
        make_copy(src, dst, args.profile)
        print(f'[gain] 복사본 생성: {dst}')
    if not os.path.isfile(dst):
        raise SystemExit(f'!! 복사본이 없습니다: {dst}')

    changes, n_prims, n_attrs = diff(src, dst)
    after = sha256(src)
    print(f'[gain] 원본 sha256 {before[:16]}…  작업 후 {"동일(무결)" if before == after else "!! 변경됨"}')
    print(f'[gain] 비교 범위: prim {n_prims}개 · 속성/관계 {n_attrs}개')
    for kind, key, old, new in changes:
        print(f'  {kind} {key}\n      원본  {old}\n      복사본 {new}')
    ok, extra, missing, other = expected_diff_ok(changes, args.profile)
    if before != after or not ok:
        print(f'[gain] 실패: 예상 밖 차이 {sorted(extra)} · 빠진 변경 {sorted(missing)} · prim 차이 {other}')
        sys.exit(1)
    print(f'[gain] PASS({args.profile}): 바뀐 속성은 계획한 {len(planned(args.profile))}개뿐 (maxForce · UR10e · 나머지 동일)')


if __name__ == '__main__':
    main()
