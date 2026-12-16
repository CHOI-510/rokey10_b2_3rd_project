#!/usr/bin/env python3
"""공구상자 A/B USD 를 '몸통 위에서 수직 파지' 용으로 변환한다 (폭 축소 + 손잡이 제거).

원본 = 손잡이 있는 0.32 x 0.145 x 0.25 m 버전. 저장소에는 변환된 것만 있다 (assets.yaml toolbox_A · toolbox_B).
 - 몸통·패널·리브·라벨 등 모든 메시의 y 좌표를 width/0.145 배 (x·z 불변, 길이 0.32 · 높이 0.25 유지)
 - HandlePost_*, GripBar 프림 삭제 (그리퍼 손바닥이 손잡이 바와 겹침)
 - grasp:* 커스텀 속성은 손잡이 기준이므로 제거, grasp:bodyWidth 추가

사용: python.sh make_narrow_toolbox.py --src <원본 폴더> --out <결과 폴더> [--width 0.110]
"""
import argparse
from pathlib import Path

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True})
from pxr import Gf, Sdf, Usd, UsdGeom  # noqa: E402

ORIG_W = 0.145
HANDLE = ('HandlePost_0', 'HandlePost_2', 'GripBar')


def convert(src: Path, dst: Path, width: float):
    stage = Usd.Stage.Open(str(src))
    root = stage.GetDefaultPrim()
    if root.GetAttribute('grasp:bodyWidth'):
        raise SystemExit(f'{src}: 이미 폭을 줄인 파일 (두 번 줄이면 안 된다)')
    f = width / ORIG_W
    for name in HANDLE:
        if root.GetChild(name):
            stage.RemovePrim(root.GetPath().AppendChild(name))
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        m = UsdGeom.Mesh(prim)
        pts = [Gf.Vec3f(p[0], p[1] * f, p[2]) for p in m.GetPointsAttr().Get()]
        m.GetPointsAttr().Set(pts)
        m.GetExtentAttr().Set([Gf.Vec3f(*(min(p[i] for p in pts) for i in range(3))),
                               Gf.Vec3f(*(max(p[i] for p in pts) for i in range(3)))])
    for attr in list(root.GetAttributes()):
        if attr.GetName().startswith('grasp:'):
            root.RemoveProperty(attr.GetName())
    root.CreateAttribute('grasp:bodyWidth', Sdf.ValueTypeNames.Float, custom=True).Set(float(width))
    root.CreateAttribute('grasp:note', Sdf.ValueTypeNames.String, custom=True).Set(
        'body top-down pinch variant: width narrowed to bodyWidth, handle removed')
    desc = root.GetAttribute('asset:description')
    if desc:
        desc.Set('Robot graspable hard-shell tool case (body pinch variant: 0.32 x %.3f x 0.25 m, no handle); Z up; base origin; SI units' % width)
    stage.GetRootLayer().Export(str(dst))
    print(f'{src.name} -> {dst} (y x{f:.4f}, handle removed)')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--width', type=float, default=0.110)
    a = ap.parse_args()
    for k in 'AB':
        convert(Path(a.src) / f'Toolbox_{k}_Gripper.usda', Path(a.out) / f'Toolbox_{k}_Gripper.usda', a.width)
    app.close()
