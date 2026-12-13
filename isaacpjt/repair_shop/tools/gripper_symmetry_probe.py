"""2F-140 빈손 열기 → 닫기 → 열기 대칭 · 관절 추종 측정 (Isaac Sim 5.1 · ROS 없음 · 파지 판정 아님)

같은 Isaac 에서 USD 만 바꿔 비교한다 (우리 통합 장면 robot1 / NVIDIA 공식 ur_gripper.usd).
팔은 같은 접힘 자세(HOME)로 고정하고, 주 손가락 관절에 같은 속도(1.5 rad/s)로 목표를 준다.

  ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim
  $ISAAC/python.sh isaacpjt/repair_shop/tools/gripper_symmetry_probe.py --headless --usd <USD> --out result.json \
      [--drive-type force|acceleration] [--stiffness S] [--damping D] [--mimic-freq F]

--drive-type / --stiffness / --damping / --mimic-freq 는 세션 레이어(저장 안 됨)에서만 바꾼다. USD 파일은 쓰지 않는다.
로컬 5.1 PhysxMimicJointAPI 스키마에는 naturalFrequency 가 없고 USD 에 custom 속성으로만 있어서, 적용 여부는 이 측정으로만 본다.
종료코드는 측정 완료 0 (판정 아님).
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--usd', required=True)
    ap.add_argument('--root', default='', help='로봇 루트 prim (기본: /World/robot1 이 있으면 그것, 없으면 /ur)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--drive-type', choices=['force', 'acceleration'], default=None)
    ap.add_argument('--stiffness', type=float, default=None)
    ap.add_argument('--damping', type=float, default=None)
    ap.add_argument('--mimic-freq', type=float, default=None)
    ap.add_argument('--hold', type=float, default=3.0, help='각 구간 유지 시간 (sim 초)')
    ap.add_argument('--label', default='')
    return ap.parse_known_args()


args, kit_args = parse()
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({'headless': args.headless, 'extra_args': kit_args})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from isaacsim.core.utils.stage import open_stage  # noqa: E402
from pxr import Usd, UsdPhysics  # noqa: E402

HOME = np.deg2rad([0, -95, 130, 55, 90, 0])
ARM_KEYS = ['shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3']
RATE = 1.5                      # rad/s · arm_motion.ArmMotion 의 손가락 속도와 같다
MIMIC = 'physxMimicJoint:rotX:naturalFrequency'


def norm(name):
    return name.replace('ur_', '', 1) if name.startswith('ur_') else name.replace('gripper_', '', 1)


def main():
    out = {'label': args.label or os.path.basename(args.usd), 'usd': os.path.abspath(args.usd),
           'overrides': {k: getattr(args, k) for k in ('drive_type', 'stiffness', 'damping', 'mimic_freq')}}
    open_stage(os.path.abspath(args.usd))
    st = omni.usd.get_context().get_stage()
    root = args.root or ('/World/robot1' if st.GetPrimAtPath('/World/robot1').IsValid() else '/ur')
    out['root'] = root
    with Usd.EditContext(st, st.GetSessionLayer()):
        for prim in st.GetPseudoRoot().GetChildren():
            if prim.GetPath().pathString == '/World':
                for c in prim.GetChildren():
                    if c.GetTypeName() == 'OmniGraph':
                        c.SetActive(False)                     # ROS 확장을 켜지 않으므로
    rprim = st.GetPrimAtPath(root)
    prims = list(Usd.PrimRange(rprim, Usd.TraverseInstanceProxies()))
    roots = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    assert len(roots) == 1, f'articulation root {len(roots)}개'
    art_path = str(roots[0].GetPath())

    # drive / mimic 원본 값 기록 + (선택) 세션 레이어 override
    main_joint = next(p for p in prims if p.IsA(UsdPhysics.Joint) and p.HasAPI(UsdPhysics.DriveAPI)
                      and norm(p.GetName()) == 'finger_joint')
    d = lambda a: main_joint.GetAttribute(f'drive:angular:physics:{a}')  # noqa: E731
    out['drive_before'] = {k: (str(d(k).Get()) if k == 'type' else float(d(k).Get())) for k in ('type', 'stiffness', 'damping', 'maxForce')}
    mimic = {p.GetName(): p for p in prims if p.IsA(UsdPhysics.Joint) and p.GetAttribute(MIMIC)}
    out['mimic_before'] = {n: {'naturalFrequency': p.GetAttribute(MIMIC).Get(), 'gearing': p.GetAttribute('physxMimicJoint:rotX:gearing').Get()}
                           for n, p in mimic.items()}
    with Usd.EditContext(st, st.GetSessionLayer()):
        if args.drive_type:
            d('type').Set(args.drive_type)
        if args.stiffness is not None:
            d('stiffness').Set(args.stiffness)
        if args.damping is not None:
            d('damping').Set(args.damping)
        if args.mimic_freq is not None:
            for p in mimic.values():
                p.GetAttribute(MIMIC).Set(float(args.mimic_freq))
    out['drive_effective_in_stage'] = {k: (str(d(k).Get()) if k == 'type' else float(d(k).Get())) for k in ('type', 'stiffness', 'damping', 'maxForce')}
    arts = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    out['solver_iterations'] = {a.GetName(): a.GetPath().pathString for a in arts}
    out['solver_iterations'] = {k.split(':')[-1]: roots[0].GetAttribute(k).Get() for k in
                                ('physxArticulation:solverPositionIterationCount', 'physxArticulation:solverVelocityIterationCount')
                                if roots[0].GetAttribute(k)}

    world = World(physics_dt=1 / 240, rendering_dt=1 / 60, stage_units_in_meters=1.0)
    world.reset()
    art = Articulation(art_path)
    names = list(art.dof_names)
    arm = np.array([next(i for i, n in enumerate(names) if k in n) for k in ARM_KEYS], dtype=np.int32)
    fingers = [i for i, n in enumerate(names) if 'finger' in n or 'knuckle' in n]
    main_i = next(i for i in fingers if norm(names[i]) == 'finger_joint')
    lo, hi = art.get_dof_limits()
    lim = (float(lo.numpy()[0][main_i]), float(hi.numpy()[0][main_i]))
    out['dof_names_gripper'] = [names[i] for i in fingers]
    out['main_limits_deg'] = [math.degrees(v) for v in lim]
    gear = {norm(n): -float(p.GetAttribute('physxMimicJoint:rotX:gearing').Get()) for n, p in mimic.items()}
    gear['finger_joint'] = 1.0           # 기대값 = -gearing * 주 관절 (mimic: q + gearing*q_ref + offset = 0)

    art.set_dof_positions(HOME[None, :], dof_indices=arm)
    art.set_dof_position_targets(HOME[None, :], dof_indices=arm)
    world.play()

    def q():
        return art.get_dof_positions().numpy()[0]

    rec = {}
    series = []
    frame = 0
    dt = 1 / 60
    phases = [('settle_open', lim[0], 2.0), ('close', lim[1], args.hold + 1.5), ('reopen', lim[0], args.hold + 1.5)]
    prev_target = lim[0]
    for name, goal, dur in phases:
        buf = []
        n = int(dur / dt)
        for k in range(n):
            step = RATE * (1 / 240) * 4
            prev_target += float(np.clip(goal - prev_target, -step, step))
            art.set_dof_position_targets(np.array([[prev_target]]), dof_indices=np.array([main_i], dtype=np.int32))
            art.set_dof_position_targets(HOME[None, :], dof_indices=arm)
            world.step(render=False)
            frame += 1
            cur = q()
            buf.append(cur[fingers])
            if frame % 6 == 0:
                series.append({'t': round(frame * dt, 3), 'phase': name, 'target_deg': math.degrees(prev_target),
                               'main_deg': math.degrees(float(cur[main_i]))})
        a = np.array(buf)
        last = a[-int(0.5 / dt):]
        mean = np.degrees(last.mean(0))
        std = np.degrees(a[-int(1.0 / dt):].std(0))
        pos = {norm(names[i]): float(mean[j]) for j, i in enumerate(fingers)}
        main_deg = pos['finger_joint']
        err = {k: pos[k] - gear[k] * main_deg for k in pos if k in gear and k != 'finger_joint'}
        sym = {}
        for a_, b_ in (('left_inner_knuckle_joint', 'right_inner_knuckle_joint'),
                       ('left_inner_finger_joint', 'right_inner_finger_joint')):
            if a_ in pos and b_ in pos:
                sym[f'{a_}-{b_}'] = pos[a_] - pos[b_]
        rec[name] = {'target_deg': math.degrees(goal), 'main_deg': main_deg, 'main_error_deg': main_deg - math.degrees(goal),
                     'joint_deg': pos, 'mimic_error_deg': err, 'mimic_error_abs_max_deg': max(abs(v) for v in err.values()),
                     'left_right_asymmetry_deg': sym, 'main_jitter_std_deg_last1s': float(std[fingers.index(main_i)])}
    out['phases'] = rec
    out['series_10hz'] = series
    with open(args.out, 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=1, default=str)
    print('[probe] saved', args.out, flush=True)
    for k, v in rec.items():
        print(f"[probe] {out['label']} {k}: main {v['main_deg']:.2f}° (err {v['main_error_deg']:+.2f}°) "
              f"mimic|err|max {v['mimic_error_abs_max_deg']:.2f}° asym {({a: round(b, 2) for a, b in v['left_right_asymmetry_deg'].items()})}", flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
