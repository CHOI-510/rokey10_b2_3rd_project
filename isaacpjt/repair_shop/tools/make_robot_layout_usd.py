#!/usr/bin/env python3
"""통합 USD 복사본에서 robot1 의 팔 장착 위치를 차체 앞쪽으로 옮기고, 떠 있던 D455 를 손목에 붙인다.

  python3 make_robot_layout_usd.py                         # 기본: 공식 설정 복사본 → …_front_arm.usd 생성 + 검증
  python3 make_robot_layout_usd.py --arm-forward 0.25      # 차체 중심에서 앞(+x)으로 0.25 m
  python3 make_robot_layout_usd.py --check-only            # 이미 만든 복사본만 원본과 비교

바꾸는 것 (그 밖의 prim · 속성은 그대로 · 원본은 읽기만 하고 sha256 으로 확인)
1) 팔 장착: /World/robot1/joints/mid_mount_joint 의 physics:localPos0 = (앞 m, 0, 0.06)   (원본 (0, 0, 0.06) = 차체 정중앙)
   mid_mount 아래로 고정/회전 관절로 이어진 모든 몸체(UR10e · 2F-140 · D455 브래킷 …)의 저장된 위치도 같은 만큼 앞으로 옮긴다
   (물리 시작 전 화면 · 관절 초기값이 새 장착점과 맞도록 · 회전은 그대로).
2) 카메라: 차체 앞 상판 모서리 위 4~5 cm 에 떠 있던 /World/robot1/chassis_link/FrontD455 (RSD455 모델 · Camera 4개)를
   손목 /World/robot1/d455_mount_link/WristD455 로 옮긴다 (원래 자리는 지움).
   팀 URDF(mobile_manipulator_set ridgeback_ur10e_2f140.urdf) 의 d455_mount_joint / d455_optical_joint 와 같은 자리 · 방향:
     d455_mount_link 기준 (0, 0, 0.015) · 보는 방향 = mount +z · 영상 오른쪽 = mount +y · 영상 아래 = mount -x
   → Camera_Pseudo_Depth 의 위치 · 방향이 d455_camera_optical_frame 과 일치하는지 검증한다.
검증: 두 스테이지의 모든 prim · 속성을 비교해 위 변경 외 차이가 있으면 실패 (종료코드 1).
주의: MoveIt / robot_state_publisher 가 쓰는 URDF 의 mid_mount_joint xyz 도 같은 값으로 바꿔야 TF 가 맞는다 (이 도구는 USD 만 바꾼다).
"""
import argparse
import hashlib
import math
import os
import shutil
import sys

from pxr import Gf, Sdf, Usd, UsdGeom

HERE = os.path.dirname(os.path.abspath(__file__))
import sys
sys.path.insert(0, os.path.dirname(HERE))
from shop_config import asset_path

ASSETS = str(asset_path('repair_shop').parent)
DEFAULT_SRC = os.path.join(ASSETS, 'environment_setting_robot1_nav_05_gripper_official.usd')
DEFAULT_DST = os.path.join(ASSETS, 'environment_setting_robot1_nav_05_front_arm.usd')
ROBOT = '/World/robot1'
MOUNT_JOINT = f'{ROBOT}/joints/mid_mount_joint'
MOUNT_BODY = f'{ROBOT}/mid_mount'
CAM_SRC = f'{ROBOT}/chassis_link/FrontD455'
CAM_DST = f'{ROBOT}/d455_mount_link/WristD455'
OPTICAL = f'{ROBOT}/d455_camera_optical_frame'
CAM_Z = 0.015                                    # URDF d455_optical_joint xyz z


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def downstream_bodies(stage, root_body):
    """root_body 에서 관절(body0 → body1)로 이어진 몸체 경로 집합 (root 포함)."""
    joints = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(f'{ROBOT}/joints')):
        b0 = prim.GetRelationship('physics:body0')
        b1 = prim.GetRelationship('physics:body1')
        if b0 and b1 and b0.GetTargets() and b1.GetTargets():
            joints.append((str(b0.GetTargets()[0]), str(b1.GetTargets()[0])))
    found, grow = {root_body}, True
    while grow:
        grow = False
        for a, b in joints:
            if a in found and b not in found:
                found.add(b)
                grow = True
    return found


def wrist_cam_orient(stage):
    """WristD455 Xform 의 orient: RSD455 내부 회전(q_FR)을 감안해 RSD455 축이 mount 축에 맞도록.
    RSD455 축 규칙(FrontD455 의 Camera prim 에서 확인): 보는 방향 = -x · 영상 위 = +z · 영상 오른쪽 = +y
    mount(URDF) 규칙: 보는 방향 = +z · 영상 위 = +x · 영상 오른쪽 = +y   → q_MR = y 축 +90°"""
    rsd = stage.GetPrimAtPath(f'{CAM_DST}/RSD455')
    q_fr = Gf.Quatd(1, 0, 0, 0)
    for op in UsdGeom.Xformable(rsd).GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeOrient:
            v = op.Get()
            q_fr = Gf.Quatd(v.GetReal(), Gf.Vec3d(v.GetImaginary()))
    q_mr = Gf.Quatd(math.cos(math.pi / 4), Gf.Vec3d(0, math.sin(math.pi / 4), 0))
    return (q_mr * q_fr.GetInverse()).GetNormalized()


def make_copy(src, dst, forward):
    shutil.copyfile(src, dst)
    stage = Usd.Stage.Open(dst)
    layer = stage.GetRootLayer()
    # 1) 팔 장착점
    joint = stage.GetPrimAtPath(MOUNT_JOINT)
    old = joint.GetAttribute('physics:localPos0').Get()
    joint.GetAttribute('physics:localPos0').Set(Gf.Vec3f(float(forward), float(old[1]), float(old[2])))
    moved = sorted(downstream_bodies(stage, MOUNT_BODY))
    for path in moved:
        prim = stage.GetPrimAtPath(path)
        if str(prim.GetParent().GetPath()) != ROBOT:
            raise SystemExit(f'!! {path} 의 부모가 {ROBOT} 가 아님 (좌표계 가정 불일치)')
        t = prim.GetAttribute('xformOp:translate')
        v = t.Get()
        t.Set(type(v)(v[0] + forward, v[1], v[2]))
    # 2) 카메라 손목으로 이동
    if not stage.GetPrimAtPath(CAM_SRC).IsValid():
        raise SystemExit(f'!! {CAM_SRC} 없음')
    if not Sdf.CopySpec(layer, CAM_SRC, layer, CAM_DST):
        raise SystemExit('!! 카메라 복사 실패')
    edit = Sdf.BatchNamespaceEdit()
    edit.Add(CAM_SRC, Sdf.Path.emptyPath)
    if not layer.Apply(edit):
        raise SystemExit('!! 원래 FrontD455 삭제 실패')
    cam = stage.GetPrimAtPath(CAM_DST)
    xf = UsdGeom.Xformable(cam)
    for name in list(cam.GetPropertyNames()):
        if name.startswith('xformOp'):
            cam.RemoveProperty(name)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(0, 0, CAM_Z))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(wrist_cam_orient(stage))
    layer.Save()
    return moved


def world_tf(stage, path):
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def check(src, dst, forward):
    a, b = Usd.Stage.Open(src), Usd.Stage.Open(dst)
    errs = []
    # 팔 장착 관절
    lp = b.GetPrimAtPath(MOUNT_JOINT).GetAttribute('physics:localPos0').Get()
    if abs(lp[0] - forward) > 1e-6 or abs(lp[2] - 0.06) > 1e-6:
        errs.append(f'mid_mount_joint localPos0={lp}')
    moved = downstream_bodies(b, MOUNT_BODY)
    yaw_fwd = world_tf(b, f'{ROBOT}/chassis_link').TransformDir(Gf.Vec3d(1, 0, 0))
    for path in moved:                                   # 월드에서 차체 앞 방향으로 forward 만큼 이동 · 회전 불변
        ta, tb = world_tf(a, path), world_tf(b, path)
        d = tb.ExtractTranslation() - ta.ExtractTranslation()
        if (d - yaw_fwd * forward).GetLength() > 1e-5:
            errs.append(f'{path} 이동량 {d}')
        if not Gf.IsClose(ta.ExtractRotationMatrix(), tb.ExtractRotationMatrix(), 1e-6):
            errs.append(f'{path} 회전 바뀜')
    # 카메라: 손목 아래에 있고 깊이 카메라 = optical frame (위치 · 보는 방향 · 영상 아래 방향)
    if b.GetPrimAtPath(CAM_SRC).IsValid():
        errs.append('FrontD455 가 아직 차체에 있음')
    depth = f'{CAM_DST}/RSD455/Camera_Pseudo_Depth'
    if not b.GetPrimAtPath(depth).IsValid():
        errs.append('손목 Camera_Pseudo_Depth 없음')
    else:
        c, o = world_tf(b, depth), world_tf(b, OPTICAL)
        pos_err = (c.ExtractTranslation() - o.ExtractTranslation()).GetLength()
        view = c.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()
        down = c.TransformDir(Gf.Vec3d(0, -1, 0)).GetNormalized()
        o_z = o.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        o_y = o.TransformDir(Gf.Vec3d(0, 1, 0)).GetNormalized()
        ang_v = math.degrees(math.acos(max(-1, min(1, Gf.Dot(view, o_z)))))
        ang_d = math.degrees(math.acos(max(-1, min(1, Gf.Dot(down, o_y)))))
        print(f'[layout] 깊이 카메라 vs d455_camera_optical_frame: 위치 {pos_err * 1000:.2f} mm · 보는 방향 {ang_v:.2f}° · 영상 아래 {ang_d:.2f}°')
        if pos_err > 0.001 or ang_v > 0.5 or ang_d > 0.5:
            errs.append('손목 카메라 자세가 optical frame 과 다름')
    # 남은 FrontD455 참조 (관계 · 문자열 속성)
    for prim in b.Traverse(Usd.TraverseInstanceProxies()):
        for r in prim.GetRelationships():
            if any('FrontD455' in str(t) for t in r.GetTargets()):
                errs.append(f'{prim.GetPath()}.{r.GetName()} 가 FrontD455 를 가리킴')
        for at in prim.GetAttributes():
            v = at.Get() if at.GetTypeName() in (Sdf.ValueTypeNames.String, Sdf.ValueTypeNames.Token) else None
            if isinstance(v, str) and 'FrontD455' in v:
                errs.append(f'{prim.GetPath()}.{at.GetName()} = {v}')
    # 그 밖의 차이: 이동한 몸체의 translate · mount 관절 · 카메라 prim 외에는 없어야 함
    allowed_attr = {(p, 'xformOp:translate') for p in moved} | {(MOUNT_JOINT, 'physics:localPos0')}
    extra = []
    for prim in a.Traverse(Usd.TraverseInstanceProxies()):
        p = str(prim.GetPath())
        if p.startswith(CAM_SRC):
            continue
        q = b.GetPrimAtPath(p)
        if not q.IsValid():
            extra.append(f'prim 사라짐 {p}')
            continue
        for at in prim.GetAttributes():
            if (p, at.GetName()) in allowed_attr:
                continue
            bt = q.GetAttribute(at.GetName())
            if not bt or repr(bt.Get()) != repr(at.Get()):
                extra.append(f'{p}.{at.GetName()}')
    for prim in b.Traverse(Usd.TraverseInstanceProxies()):
        p = str(prim.GetPath())
        if not p.startswith(CAM_DST) and not a.GetPrimAtPath(p).IsValid():
            extra.append(f'새 prim {p}')
    errs += extra[:20]
    return errs, len(moved)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--src', default=DEFAULT_SRC)
    ap.add_argument('--dst', default=DEFAULT_DST)
    ap.add_argument('--arm-forward', type=float, default=0.25, help='팔 장착점을 차체 중심에서 앞(+x)으로 옮길 거리 m')
    ap.add_argument('--check-only', action='store_true')
    ap.add_argument('--force', action='store_true', help='복사본이 이미 있어도 덮어씀')
    args = ap.parse_args()
    src, dst = os.path.abspath(args.src), os.path.abspath(args.dst)
    if src == dst:
        raise SystemExit('!! 원본과 복사본 경로가 같습니다')
    before = sha256(src)
    if not args.check_only:
        if os.path.exists(dst) and not args.force:
            raise SystemExit(f'!! 복사본이 이미 있습니다 (덮어쓰려면 --force): {dst}')
        moved = make_copy(src, dst, args.arm_forward)
        print(f'[layout] 복사본 생성: {dst} · 팔 앞으로 {args.arm_forward} m · 함께 옮긴 몸체 {len(moved)}개')
    errs, n = check(src, dst, args.arm_forward)
    after = sha256(src)
    print(f'[layout] 원본 sha256 {before[:16]}…  작업 후 {"동일(무결)" if before == after else "!! 변경됨"}')
    if before != after or errs:
        print('[layout] 실패:\n  ' + '\n  '.join(errs))
        sys.exit(1)
    print(f'[layout] PASS: 팔 장착 관절 1개 + 몸체 {n}개 위치(앞으로 {args.arm_forward} m) + D455 손목 이동 외 차이 없음')


if __name__ == '__main__':
    main()
