#!/usr/bin/env python3
"""진열대 품목 스캔 → 접근 → 위에서 집기 → 로봇 트레이 spare 홈 → 작업자 트레이 (Isaac Sim 5.1 · ROS 없음 · robot1 단독).

흐름 (GT 는 판정 · 기록에만 쓰고 계획에는 쓰지 않는다)
  1) 스캔 웨이포인트(retail_config.yaml · Nav 담당자가 교체)에서 정면 관측 → retail_3cls 로 3종 개별 검출
  2) 요청 품목 중 로봇에 가장 가까운 것 선택 → 앞면 점에 크기를 아는 직사각형을 맞춰 중심 · yaw 추정
  3) Nav2 없이 메카넘 바퀴로 품목 앞 standoff 까지 접근 (공구상자와 같은 방식)
  4) (선택) 근접 재관측으로 발자국을 다시 맞춤 → cv_pose(차체 기준 x, y, 윗면 z, yaw) = 관제가 주는 입력과 같은 계약
  5) RetailPick (위에서 집기 · 곧게 빼냄 · 운반 · spare 홈) → RetailTrayPlace (CV 재파지 · 작업자 트레이)
작업자 트레이 단계는 주행(Nav2) 대신 로봇을 고른 작업장의 트레이 정차점으로 옮겨 놓고 이어간다
(--workplace, 기본 lift_1 · --no-place 로 끔). 작업장 → 정차 위치 → 트레이 prim 대응은 locations.yaml 과
retail_config.yaml worker_tray.tray_prim_by_workplace 로 명시한다.
"""
import argparse
import json
import os
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--item', default='engine_oil', choices=['bulb_box', 'engine_oil', 'washer_fluid'])
ap.add_argument('--gui', action='store_true')
ap.add_argument('--vision-python', default=str(Path.home() / '3rd_project_ws/envs/seg13/bin/python'))
sys.path.insert(0, str(HERE.parent))
from shop_config import load_common, load_locations
retail_model = load_common('vision/models.yaml')['groups']['retail_3cls']
ap.add_argument('--vision-weights', default=os.getenv(retail_model['env']) or str(
    Path.home() / 'Downloads/shop_sets_weights_v2' / retail_model['checkpoint']))
ap.add_argument('--config', default=str(HERE / 'retail_config.yaml'))
ap.add_argument('--scan-waypoint', type=float, nargs=3, metavar=('X', 'Y', 'YAW'), default=None, help='retail_config.yaml scan_waypoint 일회성 덮어쓰기')
ap.add_argument('--standoff', type=float, default=None)
ap.add_argument('--min-front-gap', type=float, default=None,
                help='진열대 앞면 여유 하한 일회성 덮어쓰기 (테스트용 · 기본은 retail_config.yaml)')
ap.add_argument('--level', type=int, default=None, help='이 층의 품목만 대상으로 (기본: 설정 levels 전체)')
ap.add_argument('--row', choices=['near', 'far'], default=None,
                help='대상 줄: near=로봇 쪽 가까운 줄, far=안쪽 먼 줄 (far 는 같은 열의 가까운 줄 품목을 장면에서 비활성화)')
ap.add_argument('--workplace', default='lift_1', help='locations.yaml workplaces 의 작업장 이름 (기본 lift_1)')
ap.add_argument('--scan-pose', type=float, nargs=3, metavar=('TILT_DEG', 'CAM_H', 'FWD'), default=None)
ap.add_argument('--no-close-scan', action='store_true')
ap.add_argument('--shot-camera', action='store_true', help='GUI 뷰포트를 진열대/작업자 트레이 추적 카메라로 전환 (화면 녹화용)')
ap.add_argument('--no-place', action='store_true', help='spare 홈까지만 (작업자 트레이 단계 생략)')
ap.add_argument('--no-tray-scan', action='store_true', help='작업자 트레이 빈 자리 깊이 스캔(PR #114) 비활성화')
ap.add_argument('--preoccupy-tray', choices=['none', 'front'], default='none',
                help='front: 작업자 트레이 로봇 쪽 기본 자리에 공구상자 장애물을 미리 올려 빈 자리 스캔 회피를 검증')
ap.add_argument('--scan-only', action='store_true', help='스캔 · 검출 · 위치 추정까지만 (주행 · 파지 없음)')
ap.add_argument('--timeout', type=float, default=600.0, help='전체 시뮬 시간 상한 (s)')
args, kit_args = ap.parse_known_args()
if args.row is not None and args.level is None:
    ap.error('--row 를 쓰려면 --level 이 필요하다')
kit_args.append('--/app/useFabricSceneDelegate=false')

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': not args.gui, 'extra_args': kit_args})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402

from retail_grasp import retail_plan as rp  # noqa: E402
from spawn import load_config, spawn_world  # noqa: E402

OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
LOG = open(OUT / 'hook_log.txt', 'w', encoding='utf-8')
result = {'item': args.item, 'verdict': 'FAIL', 'reason': None, 'stages': {}, 'args': vars(args)}


def log(msg):
    line = f'[retail_test] {msg}'
    print(line, flush=True)
    LOG.write(line + '\n')
    LOG.flush()


def finish(reason=None):
    result['reason'] = reason
    result['verdict'] = 'PASS' if reason is None else 'FAIL'
    result['sim_time_s'] = round(sim_t[0], 3)
    (OUT / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False, default=float))
    log(f'RESULT: {result["verdict"]} reason={reason}')
    LOG.close()
    if args.gui:
        for _ in range(45):
            app.update()
    code = 0 if reason is None else 1
    sys.stdout.flush()
    try:
        app.close()
    finally:
        os._exit(code)                      # Kit 종료 훅이 종료 코드를 0 으로 덮어쓰는 것을 막는다


sim_t = [0.0]
cfg_r = rp.load_config(args.config)
if args.scan_pose:
    cfg_r['scan_pose'] = {'tilt_deg': args.scan_pose[0], 'cam_height_m': args.scan_pose[1], 'forward_m': args.scan_pose[2]}
if args.level is not None:
    cfg_r['rack']['levels'] = [args.level]
if args.standoff is not None:
    cfg_r['approach']['standoff_m'] = args.standoff
wp = dict(load_locations()[cfg_r['scan_location']])
if args.scan_waypoint:
    wp = {'x': args.scan_waypoint[0], 'y': args.scan_waypoint[1], 'yaw': args.scan_waypoint[2]}
log(f'스캔 웨이포인트(임시) {wp}')

# ── 장면: robot1 만 · 스캔 웨이포인트에 세운다 (toolbox_grasp 시험과 같은 방식) ──
cfg = load_config('pocket')
cfg['grasp_mode'] = 'physics'
# 이 시험은 100 mm 전구박스를 잡을 수 있도록 패드 캡을 2 mm 평면으로 바꾼다.
# 실제 2F-140 패드 사이 순개구 128.5 mm - 캡 2×2 mm = 124.5 mm 로, 100 mm + 2×12 mm 여유를 통과한다.
retail_hw = cfg_r.get('retail_hardware') or {}
if retail_hw:
    cfg.setdefault('unified_env', {}).setdefault('robot_hardware', {}).update(retail_hw)
r1 = next(r for r in cfg['robots'] if r['name'] == 'robot1')
cfg['standalone_spawn'] = [float(wp[key]) for key in ('x', 'y', 'yaw')]
cfg['robots'] = [r1]
cfg['spawn_from_config'] = True
cfg['build_graphs'] = False
for v in cfg.values():
    if isinstance(v, dict) and isinstance(v.get('robot_hardware'), dict):
        v['robot_hardware']['pedestal'] = 'tray'
world = spawn_world(cfg)
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

stage = get_current_stage()
rcfg = cfg['robots'][0]

from arm_link import (ArmTask, _BASE_TRAY_VIA_Q, _live_world_aabb, _quat_to_rotm, q_rot, robot_base_path, world_pose,  # noqa: E402
                      yaw_quat)
from arm_motion import SmoothArmMotion  # noqa: E402
from retail_grasp import retail_runtime as rr  # noqa: E402
from retail_grasp import retail_scan as rs  # noqa: E402

# ── 줄 선택: far(안쪽 먼 줄) 시험은 로봇 쪽 가까운 줄 전체를 비활성화해 노출 ──
# 대상 품목뿐 아니라 같은 층의 모든 가까운 줄 품목을 숨긴다. 다른 종류가 앞을 가려
# 'target blocked by front row' 로 끝나는 일을 막고, 순수하게 먼 줄 도달만 시험한다.
row_removed = []
row_extra = 0.0
row_info = {'request': args.row, 'removed_near': row_removed, 'extra_standoff_m': row_extra}
if args.row:
    root_path = cfg_r['rack']['root']
    root_prim = stage.GetPrimAtPath(root_path)
    names = [c.GetName() for c in root_prim.GetChildren() if c.IsActive()]
    items = {}
    for item_name in rp.RETAIL_ITEMS:
        for nm, info in rp.find_item_prims(names, item_name, cfg_r).items():
            if info['level'] != args.level:
                continue
            pr = stage.GetPrimAtPath(f'{root_path}/{nm}')
            tr = UsdGeom.Xformable(pr).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            items[nm] = {'item': item_name, **info, 'x': float(tr[0]), 'y': float(tr[1])}
    if not items:
        raise SystemExit(f'row_table_empty: L{args.level} {args.item}')
    near_y = max(v['y'] for v in items.values())
    near = {nm: v for nm, v in items.items() if abs(v['y'] - near_y) < 0.05}
    far = {nm: v for nm, v in items.items() if abs(v['y'] - near_y) >= 0.05}
    target_far = {nm: v for nm, v in far.items() if v['item'] == args.item}
    target_near = {nm: v for nm, v in near.items() if v['item'] == args.item}
    if args.row == 'far':
        if not target_far:
            raise SystemExit(f'row_table_incomplete: L{args.level} {args.item} 안쪽 줄 없음 · 후보 {sorted(items)}')
        if not far:
            raise SystemExit(f'row_table_incomplete: L{args.level} {args.item} 두 줄이 구분되지 않음 · 후보 {sorted(items)}')
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for nm in near:
                stage.GetPrimAtPath(f'{root_path}/{nm}').SetActive(False)
        row_removed.extend(sorted(near))
        far_y = min(v['y'] for v in target_far.values())
        near_target_y = min(v['y'] for v in target_near.values()) if target_near else near_y
        row_extra = 0.0  # 2층 단일 선반은 level_standoff(1.0 m)로도 앞면 여유 >= 0.22 m 를 확보한다
        row_info.update({'removed_near': row_removed, 'near_y': near_y, 'far_y': far_y, 'extra_standoff_m': row_extra})
        log(f'[row] far 대상: 가까운 줄 {len(near)}개 비활성화 {row_removed} · '
            f'먼 줄 y={far_y:.3f} · 차체 추가 후진 {row_extra:.3f} m')
    else:
        if not target_near:
            raise SystemExit(f'row_table_incomplete: L{args.level} {args.item} 가까운 줄 없음 · 후보 {sorted(items)}')
        log('[row] near 대상: 로봇 쪽 가까운 줄을 그대로 사용')
result['row'] = row_info

made = rr.prepare_items(stage, cfg_r)
if made:
    log(f'정적 큐브 {len(made)}개를 세션 레이어에서 강체로 변경 (전구박스)')
motion = SmoothArmMotion(world, rcfg, cfg)
motion.attach_physics(world)
world.reset()
RP = rcfg['prim']
PHYS_DT = float(world.get_physics_dt() or (1.0 / 60.0))
_gui_n = [0]


def step(n=1, render=None):
    for _ in range(n):
        if args.gui and render is None:
            world.step(render=False)
            _gui_n[0] += 1
            _gui_every = max(1, int(round(0.033 / max(1e-4, PHYS_DT))))
            if _gui_n[0] % _gui_every == 0:
                world.render()
        else:
            world.step(render=bool(args.gui) if render is None else render)
        sim_t[0] += PHYS_DT
        if sim_t[0] > args.timeout:
            finish('test_timeout')


# ── GUI 보기 카메라 (시험 물리에는 개입하지 않고 뷰포트 카메라만 바꾼다) ──
shot = {'ok': False, 'stage': stage}
if args.gui and args.shot_camera:
    from omni.kit.viewport.utility import get_active_viewport  # noqa: E402
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        cam_ = UsdGeom.Camera.Define(stage, '/World/RetailShotCam')
        cam_.CreateFocalLengthAttr(20.0)
        cam_.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))
    vp_ = get_active_viewport()
    if vp_ is not None:
        vp_.camera_path = '/World/RetailShotCam'
        shot['ok'] = True
        log('GUI 샷 카메라 활성: /World/RetailShotCam')
    else:
        log('WARN GUI 샷 카메라를 활성 뷰포트에 연결하지 못함')


def _shot_look_at(eye, target):
    f = target - eye; f = f / np.linalg.norm(f)
    r = np.cross(f, np.array([0.0, 0.0, 1.0])); r = r / np.linalg.norm(r)
    u = np.cross(r, f)
    m = Gf.Matrix4d(1.0)
    for i, v in enumerate((r, u, -f)):
        m.SetRow(i, Gf.Vec4d(*map(float, v), 0))
    m.SetRow(3, Gf.Vec4d(*map(float, eye), 1))
    return m


def shot_view(phase, focus, yaw=None):
    if not shot['ok']:
        return
    target = np.asarray(focus, float)
    if phase == 'pick':
        eye = target + np.array([3.2, 3.6, 1.85])
    elif yaw is not None:
        fwd_v = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        right_v = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
        eye = target - 2.0 * fwd_v + 2.8 * right_v + np.array([0.0, 0.0, 1.95])
    else:
        eye = target + np.array([2.4, 3.6, 2.15])
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        xf = UsdGeom.Xformable(stage.GetPrimAtPath('/World/RetailShotCam'))
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(_shot_look_at(eye, target))


def run(name, fn, timeout=30.0):
    t0 = sim_t[0]
    while sim_t[0] - t0 < timeout:
        r = fn()
        if r == 'done':
            log(f'  {name}: done ({sim_t[0] - t0:.2f}s)')
            return True
        if r == 'fail':
            log(f'  {name}: FAIL (IK/limit)')
            return False
        step()
    log(f'  {name}: TIMEOUT')
    return False


step(24, render=False)
shot_view('pick', np.array([float(wp['x']), float(wp['y']) - 1.5, 0.95]))
levels = rr.rack_levels(stage, cfg_r)
log('진열대 층: ' + ', '.join(f'{k}: 윗면 {v["top"]:.2f} 천장 {v["ceiling"]} 앞y {v["front_y"]:.2f}' for k, v in levels.items()))
L, W, H = rp.item_dims(args.item)
cam_path = rs.cam_path_of(rcfg)
cam_prim = stage.GetPrimAtPath(cam_path)
fx = fy = None
_cam = {}


def shoot(tag):
    """현재 손목 카메라로 RGB · 깊이 촬영 → (rgb, depth, intrinsics, cam_rot, cam_pos)."""
    global fx, fy
    if 'rgb' not in _cam:                         # 렌더 프로덕트는 한 번만 만든다 (detach 하면 Replicator 가 오류를 낸다)
        rp_ = rep.create.render_product(cam_path, (640, 480))
        _cam['rgb'] = rep.AnnotatorRegistry.get_annotator('rgb')
        _cam['depth'] = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        _cam['rgb'].attach([rp_])
        _cam['depth'].attach([rp_])
    for _ in range(8):
        step(1, render=True)
    rgb = np.asarray(_cam['rgb'].get_data())
    depth = np.asarray(_cam['depth'].get_data(), np.float32)
    if rgb.size == 0 or depth.shape != (480, 640):
        finish(f'{tag}_camera_empty')
    cam = UsdGeom.Camera(cam_prim)
    fx = fy = 640 * float(cam.GetFocalLengthAttr().Get()) / float(cam.GetHorizontalApertureAttr().Get())
    cp, cq = world_pose(cam_path)
    Image.fromarray(rgb[..., :3].astype(np.uint8)).save(OUT / f'{tag}_rgb.png')
    np.save(OUT / f'{tag}_depth.npy', depth)
    return rgb, depth, _quat_to_rotm(cq), np.asarray(cp, float)


def detect_and_fit(tag, expect_xy=None):
    """촬영 → 추론 → 같은 클래스 검출 선택 → 앞면 점에 발자국 맞춤. 반환 dict(center, yaw_long, top_z, residual, ...)."""
    rgb, depth, Rc, cp = shoot(tag)
    det_dir = OUT / f'{tag}_detections'
    try:
        records = rs.run_inference(args.vision_python, args.vision_weights, OUT / f'{tag}_rgb.png', det_dir,
                                   confidence=float(cfg_r['vision']['confidence']) * 0.5,
                                   pump_fn=(world.render if args.gui else None))
    except Exception as exc:  # noqa: BLE001
        log(f'추론 오류: {exc} {getattr(exc, "stderr", "")}')
        finish('scan_inference_error')
    cands = []
    for rec in records:
        try:
            pts = rs.mask_world_points(np.load(det_dir / rec['mask']), depth, fx, fy, 320., 240., Rc, cp)
        except ValueError as exc:
            log(f'  깊이 부족 검출 제외 {rec["class"]} {rec["confidence"]:.2f}: {exc}')
            continue
        rec = {**rec, 'world': np.median(pts, axis=0).tolist(), 'n_points': int(len(pts))}
        cands.append((rec, pts))
    log(f'[{tag}] 검출 {[(r["class"], round(r["confidence"], 2), np.round(r["world"], 2).tolist()) for r, _ in cands]}')
    result['stages'][f'{tag}_detections'] = [r for r, _ in cands]
    lv_ok = [levels[k] for k in cfg_r['rack']['levels'] if k in levels]
    z_lo = min(l['top'] for l in lv_ok)
    z_hi = max(l['top'] for l in lv_ok) + H + 0.05
    base_xy = np.asarray(world_pose(robot_base_path(rcfg))[0][:2])
    # 선반 앞턱 평면(수직 몸통 점 부족) 오검출이 실제 품목을 가리거나 선택되지 않도록 먼저 제외
    valid_cands = []
    for r_, p_ in cands:
        zb_r = max((l['top'] for l in lv_ok if l['top'] <= r_['world'][2] + 0.02), default=z_lo)
        h_r = rp.item_dims(r_['class'])[2] if r_['class'] in ('bulb_box', 'engine_oil', 'washer_fluid') else H
        band_r = p_[(p_[:, 2] > zb_r + 0.30 * h_r) & (p_[:, 2] < zb_r + 0.90 * h_r)]
        if len(band_r) < 20:
            log(f'  [{tag}] 선반 모서리/평면 오검출 제외 {r_["class"]} conf={r_["confidence"]:.2f} (수직 점 {len(band_r)}개)')
            continue
        valid_cands.append((r_, p_))
    try:
        # 앞줄 가림 판정(blocked_by_front)은 항상 실제 로봇 위치(base_xy) 기준 시선으로 계산해야 앞·뒷줄 상호 오차단이 생기지 않는다
        ranked = rp.choose_detection([r for r, _ in valid_cands], args.item, base_xy, min_conf=float(cfg_r['vision']['confidence']),
                                     z_range=(z_lo, z_hi), lateral_m=float(cfg_r['rack'].get('block_lateral_m', 0.12)),
                                     return_all=True)
    except ValueError:
        finish(f'{tag}_target_not_detected')
    if expect_xy is not None:
        exp_xy = np.asarray(expect_xy, float)[:2]
        ranked.sort(key=lambda d: float(np.linalg.norm(np.asarray(d['world'][:2]) - exp_xy)))
    out = None
    for sel in ranked:
        pts = next(p for r, p in valid_cands if r is sel)
        zb = max((l['top'] for l in lv_ok if l['top'] <= sel['world'][2] + 0.02), default=z_lo)
        band = pts[(pts[:, 2] > zb + 0.35 * H) & (pts[:, 2] < zb + 0.85 * H)]
        if len(band) < 30:
            log(f'  [{tag}] 후보 {np.round(sel["world"], 2).tolist()} 상부 띠 점 부족 ({len(band)}개) → 다음 후보 시도')
            continue
        try:
            fit = rp.fit_footprint(band[:, :2], cp[:2], (L, W))
        except ValueError as exc:
            log(f'  [{tag}] 후보 발자국 맞춤 실패 ({exc}) → 다음 후보 시도')
            continue
        top_z = float(np.percentile(pts[:, 2], 98))
        out = {'sel': sel, 'center': fit['center'], 'yaw_long': fit['yaw_long'], 'residual_m': fit['residual_m'],
               'top_z': top_z, 'shelf_z': zb, 'n_band': int(len(band)), 'cam_xy': cp[:2]}
        break
    if out is None:
        finish(f'{tag}_not_enough_points_in_band')
    log(f'[{tag}] 선택 {sel["class"]} conf {sel["confidence"]:.2f} · 중심 {np.round(fit["center"], 3).tolist()} · '
        f'긴변 yaw {math.degrees(fit["yaw_long"]):.0f}° · 맞춤 잔차 {fit["residual_m"] * 1000:.1f} mm · 윗면 z {top_z:.3f}')
    return out


def _level_of(z_bottom):
    return min(levels, key=lambda k: abs(levels[k]['top'] - z_bottom))


def gt_nearest(center_xyz):
    """판정 · 기록 전용: 같은 층의 가장 가까운(xy) 같은 종류 prim 의 실제 위치와 yaw (계획에는 쓰지 않는다). center_xyz[2] = 품목 바닥 z."""
    root = cfg_r['rack']['root']
    names = [c.GetName() for c in stage.GetPrimAtPath(root).GetChildren()]
    best = None
    for n in rp.find_item_prims(names, args.item, cfg_r):
        p = world_pose(rr.resolve_rigid_body_path(f'{root}/{n}'))
        if abs(rp.find_item_prims([n], args.item, cfg_r)[n]['level'] - _level_of(center_xyz[2])) > 0:
            continue
        d = float(np.linalg.norm(np.asarray(p[0][:2]) - np.asarray(center_xyz[:2])))
        if best is None or d < best[0]:
            R = _quat_to_rotm(p[1])
            best = (d, f'{root}/{n}', np.array(p[0]), math.atan2(R[1, 0], R[0, 0]))
    return best


def report_gt(tag, fit):
    gt = gt_nearest([fit['center'][0], fit['center'][1], fit['top_z'] - H])
    if gt is None:
        return
    d, path, pos, yaw = gt
    result['stages'][f'{tag}_vs_gt'] = {'prim': path, 'center_err_mm': float(d * 1000), 'gt_center': pos.tolist(), 'gt_asset_yaw_deg': math.degrees(yaw)}
    log(f'[{tag}] GT 비교(기록용): {path} · 중심 오차 {d * 1000:.1f} mm · 에셋 yaw {math.degrees(yaw):.0f}°')


# ── 1) 스캔 웨이포인트 정면 관측 ────────────────────────────────────────
if not run('open', lambda: motion.gripper(False), 10):
    finish('gripper_open_failed')
try:
    sp_ = cfg_r.get('scan_pose', {})
    q_scan = rs.observe_joints(motion, rcfg, cam_path, tilt_deg=float(sp_.get('tilt_deg', 8.0)), cam_height=float(sp_.get('cam_height_m', 1.05)), forward_m=float(sp_.get('forward_m', 0.30)))
except ValueError as exc:
    finish(str(exc))
if not run('scan_pose', lambda: motion.goto_joints(q_scan), 25):
    finish('scan_pose_unreachable')
step(8)
# 진열대 전체가 카메라에 들어오는지 (사용자 요구: 스캔 웨이포인트에서 서랍이 모두 보여야 함)
rack_lo = min(l['x'][0] for l in levels.values())
rack_hi = max(l['x'][1] for l in levels.values())
lv_use = [levels[k] for k in cfg_r['rack']['levels'] if k in levels]
yy = lv_use[0]['front_y']
corners = np.array([[x, yy, z] for x in (rack_lo, rack_hi) for z in (min(l['top'] for l in lv_use), max(l['top'] for l in lv_use) + H)])
_, depth_probe, Rc_probe, cp_probe = shoot('probe')
px, front = rs.project_corners(corners, Rc_probe, cp_probe, fx, fx, 320., 240., (640, 480))
inside = front & (px[:, 0] >= 0) & (px[:, 0] < 640) & (px[:, 1] >= 0) & (px[:, 1] < 480)
result['stages']['rack_view'] = {'corners_px': px.tolist(), 'inside': inside.tolist()}
log(f'진열대 가시성: 사용 층 모서리 4개 중 화면 안 {int(inside.sum())}개 · px {np.round(px).tolist()}')
if not inside.all():
    finish('rack_not_fully_visible_from_scan_waypoint')
far = detect_and_fit('far')
report_gt('far', far)
if args.scan_only:
    finish(None)

# ── 2) Nav2 없이 접근 ──────────────────────────────────────────────────
from toolbox_grasp.scan_geometry import approach_goal  # noqa: E402
from leader_follower_ctrl import MecanumFormationDriver, RIDGEBACK_WHEEL_NAMES  # noqa: E402
yaw_r = float(wp['yaw'])
fwd = np.array([math.cos(yaw_r), math.sin(yaw_r)])
lvl_sel = _level_of(far['shelf_z'])
level_standoff = float(cfg_r['approach'].get('standoff_by_level', {}).get(lvl_sel, cfg_r['approach']['standoff_m']))
if args.standoff is not None:
    standoff = float(args.standoff)
else:
    standoff = level_standoff + row_extra
log(f'선택 품목 층 {lvl_sel} (index) → 정차 거리 {standoff:.2f} m (층 {level_standoff:.2f} + 줄 {row_extra:.2f})')
result['row']['standoff_m'] = standoff
goal = approach_goal(far['center'], yaw_r, standoff)
box = _live_world_aabb(robot_base_path(rcfg))
front_gap = None
if box is not None:
    front_len = float(max(np.dot(c, fwd) for c in [(x, y) for x in (box[0][0], box[1][0]) for y in (box[0][1], box[1][1])])
                      - np.dot(np.asarray(world_pose(robot_base_path(rcfg))[0][:2]), fwd))
    shelf_front = float(np.dot(np.array([0.0, lv_use[0]['front_y']]), fwd))
    front_gap = (shelf_front - float(np.dot(np.asarray(goal[:2]), fwd))) - front_len
    min_gap = float(args.min_front_gap) if args.min_front_gap is not None else float(cfg_r['approach']['min_front_gap_m'])
    log(f'접근 목표 {np.round(goal, 3).tolist()} · 차체 앞면 ↔ 진열대 앞 가장자리 여유 {front_gap:.3f} m (하한 {min_gap:.3f} m)')
    if front_gap < min_gap:
        finish(f'approach_too_close ({front_gap:.3f} m)')
# 안쪽 줄은 차체가 진열대에 더 가까이 정차한다. FRONT_HOME 은 판 앞여유가 0 mm 수준이라
# 주행 전에 팔을 뒤쪽(로봇 트레이 경유 자세)으로 접어 두고, 그 자세에서 접근 계획을 시작한다.
drive_q = _BASE_TRAY_VIA_Q if args.row == 'far' else rs.FRONT_HOME
if not run('drive_home', lambda: motion.goto_joints(drive_q), 25):
    finish('drive_home_failed')
names = list(motion.robot.dof_names)
wheels = np.array([names.index(w) for w in RIDGEBACK_WHEEL_NAMES], np.int32)
driver = MecanumFormationDriver(goal[:2], goal[2], v_max=float(cfg_r['approach']['v_max']), w_max=float(cfg_r['approach']['w_max']),
                                pos_tol_m=float(cfg_r['approach']['pos_tol_m']))
t_drive = sim_t[0]
arrived = False
dist = dyaw = float('nan')
while sim_t[0] - t_drive < float(cfg_r['approach']['drive_timeout_s']):
    bp, bq = world_pose(f'{RP}/base_link')
    rot = _quat_to_rotm(bq)
    rates, arrived, dist, dyaw = driver.compute(np.asarray(bp[:2]), math.atan2(rot[1, 0], rot[0, 0]))
    motion.robot.set_dof_velocity_targets(rates, dof_indices=wheels)
    if arrived:
        break
    step()
motion.robot.set_dof_velocity_targets(np.zeros(4), dof_indices=wheels)
log(f'접근 주행: arrived={arrived} 거리오차 {dist:.3f} m yaw오차 {math.degrees(dyaw):.1f}°')
result['stages']['approach'] = {'arrived': bool(arrived), 'dist_err_m': float(dist), 'goal': list(goal), 'front_gap_m': front_gap}
if not arrived:
    finish('approach_drive_timeout')
step(16)

# ── 3) 근접 재관측 ─────────────────────────────────────────────────────
fit = far
if cfg_r['vision']['close_scan'] and not args.no_close_scan:
    z_mid = far['shelf_z'] + 0.5 * H
    # 카메라를 너무 높이(1.20 m) 올리면 팔뚝(ur_forearm_link)이 렌즈 중앙을 가로막으므로 시야가 트인 정면 높이(0.95~1.06 m)로 관측
    cam_h = float(np.clip(z_mid + 0.08, 0.95, 1.06))
    tilt = float(np.clip(math.degrees(math.atan2(cam_h - z_mid, float(cfg_r['vision']['close_scan_dist_m']))), 3.0, 12.0))
    try:
        q_close = rs.observe_joints(motion, rcfg, cam_path, tilt_deg=tilt, cam_height=cam_h)
        if not run('close_scan_pose', lambda: motion.goto_joints(q_close), 25):
            raise ValueError('close_scan_pose_unreachable')
        step(30)
        fit = detect_and_fit('close', expect_xy=far['center'])
        report_gt('close', fit)
        if np.linalg.norm(fit['center'] - far['center']) > 0.15 or abs(fit['top_z'] - (fit['shelf_z'] + H)) > 0.09:
            log('WARN 근접 재관측 중심/높이가 원거리 추정과 크게 다름 → 원거리 값 사용')
            fit = far
    except (ValueError, SystemExit) as exc:
        log(f'WARN 근접 재관측 생략: {exc}')
        fit = far
    if not run('back_home', lambda: motion.goto_joints(drive_q), 25):
        finish('back_home_failed')

# ── 4) 집기 (관제가 주는 cv_pose 계약: 차체 기준 x, y, 윗면 z, yaw) ──
bp, bq = world_pose(robot_base_path(rcfg))
from arm_link import q_inv  # noqa: E402

top_in_base = q_rot(q_inv(bq), np.array([fit['center'][0], fit['center'][1], fit['top_z']]) - np.asarray(bp))
yaw_base = fit['yaw_long'] - float(2 * math.atan2(yaw_quat(bq)[3], yaw_quat(bq)[0]))
cv_pose = (float(top_in_base[0]), float(top_in_base[1]), float(top_in_base[2]), float(yaw_base))
result['cv_pose'] = list(cv_pose)
log(f'cv_pose(차체 기준) {np.round(cv_pose, 3).tolist()}')
held = {}
task = rr.RetailPick('retail-1', 'pick', args.item, motion, rcfg, cfg, held, cv_pose=cv_pose, world=world, camera=None, config=cfg_r)
bp_pick, _ = world_pose(robot_base_path(rcfg))
shot_focus_pick = np.array([0.5 * (fit['center'][0] + bp_pick[0]),
                           0.5 * (fit['center'][1] + bp_pick[1]) + 0.15,
                           0.50 + 0.50 * fit['top_z']])
shot_view('pick', shot_focus_pick)
t_pick = sim_t[0]
while not task.done and sim_t[0] - t_pick < 240:
    step()
    task.step(sim_t[0])
result['stages']['pick'] = {'ok': bool(task.ok), 'reason': task.reason, 'sim_s': round(sim_t[0] - t_pick, 2), 'collisions': list(task.collisions)}
log(f'pick 종료 ok={task.ok} reason={task.reason!r} · {sim_t[0] - t_pick:.1f}s · 충돌 {task.collisions[:3]}')
if not task.ok:
    finish(task.reason or 'pick_failed')
if args.no_place:
    finish(None)

# ── 5) 작업자 트레이: 관제 작업장 → 정차 위치 → 명시 트레이 prim ──
st = cfg_r.get('worker_tray', {})
locs_doc = load_common('locations.yaml')
locs = locs_doc['locations']
wps = locs_doc.get('workplaces') or {}
wp_cfg = wps.get(args.workplace)
tray_loc_name = (wp_cfg or {}).get('tray')
if not tray_loc_name or tray_loc_name not in locs:
    finish(f'workplace_tray_location_missing: {args.workplace}')
tray_prim = (st.get('tray_prim_by_workplace') or {}).get(args.workplace)
if not tray_prim:
    finish(f'worker_tray_prim_not_configured: {args.workplace}')
loc = locs[tray_loc_name]
result['stages']['worker_tray_target'] = {'workplace': args.workplace, 'location': tray_loc_name, 'prim': tray_prim}
bp, bq = world_pose(robot_base_path(rcfg))
yaw_old = float(2 * math.atan2(yaw_quat(bq)[3], yaw_quat(bq)[0]))
dyaw_t = float(loc['yaw']) - yaw_old
c, s = math.cos(dyaw_t), math.sin(dyaw_t)
_p_, _o_ = motion.robot.get_world_poses()           # 물리 루트의 실시간 자세 (prim xform 은 주행 후 갱신되지 않는다)
rp_root = np.asarray(_p_.numpy() if hasattr(_p_, 'numpy') else _p_, float).reshape(-1, 3)[0]
rq_root = np.asarray(_o_.numpy() if hasattr(_o_, 'numpy') else _o_, float).reshape(-1, 4)[0]
rel = np.asarray(rp_root[:2]) - np.asarray(bp[:2])
new_root_xy = np.array([loc['x'], loc['y']]) + np.array([c * rel[0] - s * rel[1], s * rel[0] + c * rel[1]])
item_prim = held['item']
ip, iq = world_pose(held['item_rb'])
irel = np.asarray(ip[:2]) - np.asarray(bp[:2])
new_item_xy = np.array([loc['x'], loc['y']]) + np.array([c * irel[0] - s * irel[1], s * irel[0] + c * irel[1]])
from arm_link import q_mul, set_world_pose  # noqa: E402

dq = np.array([math.cos(dyaw_t / 2), 0, 0, math.sin(dyaw_t / 2)])
log(f'(Nav2 대역) 작업장 {args.workplace} → {tray_loc_name} 정차점 ({loc["x"]}, {loc["y"]}, yaw {loc["yaw"]}) · 트레이 {tray_prim} 로 옮김 · 품목도 함께')
q_dof_ = np.asarray(motion.robot.get_dof_positions(), float).reshape(1, -1)
motion.robot.set_world_poses(positions=np.array([[new_root_xy[0], new_root_xy[1], rp_root[2]]]), orientations=np.asarray(q_mul(dq, np.asarray(rq_root)))[None, :])
set_world_pose(held['item_rb'], np.array([new_item_xy[0], new_item_xy[1], ip[2]]), q_mul(dq, np.asarray(iq)))
motion.robot.set_dof_positions(q_dof_)
motion.robot.set_dof_position_targets(q_dof_)
motion.robot.set_dof_velocities(np.zeros((1, len(names))))
step(max(4, int(round(0.10 / PHYS_DT))))
motion.reset_interpolation()
step(max(2, int(round(0.04 / PHYS_DT))))
_p2_ = motion.robot.get_world_poses()[0]
_p2_ = np.asarray(_p2_.numpy() if hasattr(_p2_, 'numpy') else _p2_, float).reshape(-1, 3)[0]
_it_ = world_pose(held['item_rb'])[0]
log(f'[진단] 순간이동 후 팔 관절(°) {np.round(np.rad2deg(motion._positions(motion.arm))).astype(int).tolist()} · 루트 {np.round(_p2_, 3).tolist()} · 품목 {np.round(_it_, 3).tolist()}')
cfg['arm']['tray_scan'] = not bool(args.no_tray_scan)
from retail_grasp import retail_place as rpl  # noqa: E402

if args.preoccupy_tray == 'front':
    from shop_config import asset_path as _asset_path
    from unified_env import spawn_dynamic_item as _spawn_dyn
    _tb_pre = _live_world_aabb(tray_prim)
    if _tb_pre is not None:
        _yaw_loc = float(loc['yaw'])
        _fwd_loc = np.array([math.cos(_yaw_loc), math.sin(_yaw_loc)])
        _ctr_pre = 0.5 * (np.asarray(_tb_pre[0][:2]) + np.asarray(_tb_pre[1][:2]))
        _half_pre = 0.5 * (np.asarray(_tb_pre[1][:2]) - np.asarray(_tb_pre[0][:2]))
        _hfwd_pre = float(abs(_fwd_loc[0]) * _half_pre[0] + abs(_fwd_loc[1]) * _half_pre[1])
        _obst_xy = _ctr_pre - _fwd_loc * max(0.0, _hfwd_pre - float(st.get('near_edge_inset_m', 0.16)))
        _obst_prim = '/World/items/tray_preoccupy_toolbox_A'
        _spawn_dyn(stage, _obst_prim, str(_asset_path('toolbox_A')),
                   (float(_obst_xy[0]), float(_obst_xy[1])), float(_tb_pre[1][2]), yaw_deg=0.0, mass_kg=1.2)
        step(20)
        result['stages']['preoccupy_tray'] = {'prim': _obst_prim, 'xy': _obst_xy.tolist()}
        log(f'작업자 트레이 선점 장애물 배치: {_obst_prim} @ {np.round(_obst_xy, 3).tolist()}')

pt = rpl.RetailTrayPlace('retail-2', 'place', st.get('preset', 'tray'), motion, rcfg, cfg, held,
                         tray_prim=tray_prim, world=world, camera=None, config=cfg_r, cam_path=cam_path)
_tray_box = _live_world_aabb(tray_prim)
_rb_place = motion.robot.get_world_poses()[0]
rb_pos = np.asarray(_rb_place.numpy() if hasattr(_rb_place, 'numpy') else _rb_place, float).reshape(-1, 3)[0]
if _tray_box is not None:
    tc = 0.5 * (np.asarray(_tray_box[0]) + np.asarray(_tray_box[1]))
    shot_focus_place = np.array([0.5 * (tc[0] + rb_pos[0]), 0.5 * (tc[1] + rb_pos[1]), 0.75])
else:
    shot_focus_place = np.array([rb_pos[0] - 0.6, rb_pos[1], 0.75])
shot_view('place', shot_focus_place, yaw=float(loc['yaw']))
t_pl = sim_t[0]
while not pt.done and sim_t[0] - t_pl < 300:
    step()
    pt.step(sim_t[0])
    if pt.obs_request and pt.obs_result is None:                     # CV 관측 요청 처리 (관제에서는 ROS 비전 노드가 맡는 자리)
        req = pt.obs_request
        if req.get('name') == 'worker_tray_scan':
            _, depth_w, Rc_w_usd, cp_w = shoot('worker_tray_scan')
            Rc_w_cv = Rc_w_usd @ np.diag([1.0, -1.0, -1.0])
            try:
                pt.obs_result = rpl.occupancy_from_camera(
                    depth_w, fx, fy, cp_w, Rc_w_cv,
                    tray_bounds=req['tray_bounds'],
                    surface_z=req['surface_z'],
                    cx=320.0, cy=240.0,
                    min_height_m=req.get('min_height_m', 0.02),
                )
            except ValueError as exc:
                log(f'작업자 트레이 깊이 스캔 실패: {exc}')
                pt.obs_result = {}
        else:
            _, depth_t, Rc_t, cp_t = shoot('tray')
            pts_t = rs.depth_world_points(depth_t, fx, fy, 320., 240., Rc_t, cp_t)
            try:
                fit_t = rp.fit_tray_item(pts_t, req['surface_z'], req['region_center_xy'], req['region_half_xy'], min_height_m=req.get('min_height_m', 0.02))
                pt.obs_result = {'center_xy': np.asarray(fit_t['center_xy']), 'yaw_long': fit_t['yaw_long'], 'top_z': fit_t['top_z']}
                result['stages']['tray_cv'] = {k: (np.asarray(v).tolist() if hasattr(v, '__len__') else v) for k, v in fit_t.items()}
            except ValueError as exc:
                log(f'트레이 CV 실패: {exc}')
                pt.obs_result = {}
        pt.obs_result = pt.obs_result or {}
result['stages']['place'] = {'ok': bool(pt.ok), 'reason': pt.reason, 'sim_s': round(sim_t[0] - t_pl, 2), 'info': pt.place_info, 'collisions': list(pt.collisions)}
log(f'place(작업자 트레이) 종료 ok={pt.ok} reason={pt.reason!r} · {sim_t[0] - t_pl:.1f}s · 충돌 {pt.collisions[:3]}')
if not pt.ok:
    finish(pt.reason or 'place_failed')
step(20)
fp, _ = world_pose(rr.resolve_rigid_body_path(item_prim))
on_tray = None
box = _live_world_aabb(tray_prim)
if box is not None and box[0][0] - 0.02 <= fp[0] <= box[1][0] + 0.02 and box[0][1] - 0.02 <= fp[1] <= box[1][1] + 0.02:
    on_tray = {'tray': tray_prim, 'item_z': float(fp[2]), 'tray_top_z': float(box[1][2])}
result['stages']['final'] = {'item': np.asarray(fp).tolist(), 'on_worker_tray': on_tray}
log(f'최종 품목 위치 {np.round(fp, 3).tolist()} · 작업자 트레이 {on_tray}')
finish(None if on_tray and on_tray['item_z'] >= on_tray['tray_top_z'] - 0.01 else 'not_on_worker_tray')
