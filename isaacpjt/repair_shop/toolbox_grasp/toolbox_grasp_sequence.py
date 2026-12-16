# ── 1) 관찰 자세 · 손목 카메라 ───────────────────────────────────────────
if not run('open', lambda: motion.gripper(False), 10):
    finish('gripper_open_failed')
table_z_guess = args.table_z if (args.return_to_shelf and args.table_z is not None) else (0.45 if args.current_scene else 0.80)
from arm_link import _TABLE_CLEAR_Q, set_world_pose  # noqa: E402
if args.return_to_shelf:
    # ── 정리: 작업자 트레이 스캔 (사선) → AI 탐지 → 대상 선택 → 아래 기존 상공 CV 파지로 이어짐 ──────────
    # 수직(90°)으로 내려다보면 공구상자 A/B 윗면이 비슷해 구분이 안 되므로 옆면 라벨이 보이도록 사선에서 본다.
    if not run('open', lambda: motion.gripper(False), 10):
        finish('gripper_open_failed')
    home_scan = np.deg2rad([0, -95, 130, 55, 90, 0])
    if not run('scan_home', lambda: motion.goto_joints(home_scan), 20):
        finish('scan_home_failed')
    cam_path = f'{rprim}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
    cp, cq = world_pose(cam_path)
    tp, tq = world_pose(rcfg['tcp_prim'])
    tool_r = _quat_to_rotm(tq)
    rel_p = tool_r.T @ (np.asarray(cp) - np.asarray(tp))
    rel_r = tool_r.T @ _quat_to_rotm(cq)
    tray_c = np.array([TRAY_CENTER[0], TRAY_CENTER[1], float(table_z_guess) + 0.10])   # 관제가 아는 트레이 중심 (상자 높이 중간쯤을 봄)
    back = np.append(np.asarray(base_xy, float) - tray_c[:2], 0.0)       # 트레이 → 로봇 수평 방향 (로봇이 어느 방향에 서도 동일)
    back /= np.linalg.norm(back)
    scanned = False
    for tilt_try in (args.scan_tilt_deg, args.scan_tilt_deg + 10, args.scan_tilt_deg - 10, args.scan_tilt_deg + 20):
        t_ = math.radians(tilt_try)
        dist_h = 0.55
        cam_pos = tray_c + back * dist_h + np.array([0, 0, dist_h * math.tan(t_)])
        zc = cam_pos - tray_c
        zc /= np.linalg.norm(zc)                                          # 카메라 +Z = 시선 반대 방향
        xc = np.cross([0.0, 0.0, 1.0], zc)
        xc /= np.linalg.norm(xc)
        yc = np.cross(zc, xc)
        desired_cam = np.column_stack((xc, yc, zc))
        desired_tool = desired_cam @ rel_r.T
        scan_pos = cam_pos - desired_tool @ rel_p
        scan_q = _rotm_to_quat(desired_tool)
        if motion.can_reach(scan_pos, scan_q) and run(f'scan_pose_{tilt_try:.0f}', lambda: motion.goto(scan_pos, scan_q), 20):
            scanned = True
            log(f'  트레이 스캔 자세: 시선 {tilt_try:.0f}° 사선 · 카메라 {np.round(cam_pos, 3).tolist()}')
            break
    if not scanned:
        finish('scan_pose_unreachable')
    step(40)
    if 'SCAN_ANN' not in globals():
        SCAN_RP = rep.create.render_product(cam_path, (640, 480))
        SCAN_ANN = {k: rep.AnnotatorRegistry.get_annotator(k) for k in ('rgb', 'distance_to_image_plane')}
        for _a in SCAN_ANN.values():
            _a.attach([SCAN_RP])
    for _ in range(6):
        step(1, render=True)
    scan_rgb = np.asarray(SCAN_ANN['rgb'].get_data())
    scan_depth = np.asarray(SCAN_ANN['distance_to_image_plane'].get_data(), np.float32)
    if scan_rgb.size == 0 or scan_depth.shape != scan_rgb.shape[:2]:
        finish('scan_camera_invalid')
    scan_img = OUT / f'tray_scan_{LOAD_IDX}.png'
    Image.fromarray(scan_rgb[..., :3].astype(np.uint8)).save(scan_img)
    np.save(OUT / f'tray_scan_{LOAD_IDX}_depth.npy', scan_depth)
    scan_dir = OUT / f'tray_scan_{LOAD_IDX}_det'
    clean_env = os.environ.copy()
    for key in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH', 'LD_PRELOAD', 'PYTHONNOUSERSITE'):
        clean_env.pop(key, None)
    try:
        subprocess.run([args.vision_python, str(HERE / 'scan_inference.py'), '--image', str(scan_img),
                        '--weights', args.vision_weights, '--weights', args.retail_weights, '--output', str(scan_dir)],
                       capture_output=True, text=True, timeout=120, check=True, env=clean_env)
        records = json.loads((scan_dir / 'detections.json').read_text())
    except (OSError, subprocess.SubprocessError, ValueError) as exc:
        log(f'트레이 스캔 추론 오류: {exc}; stderr={getattr(exc, "stderr", "")}')
        finish('scan_inference_error')
    from scan_geometry import project_mask_center, choose_target, suppress_cross_class
    cam_prim_ = UsdGeom.Camera(stage.GetPrimAtPath(cam_path))
    focal = 640 * float(cam_prim_.GetFocalLengthAttr().Get()) / float(cam_prim_.GetHorizontalApertureAttr().Get())
    cp, cq = world_pose(cam_path)
    detected = []
    for record in records:
        try:
            xyz = project_mask_center(np.load(scan_dir / record['mask']), scan_depth, focal, focal, 320., 240.,
                                      _quat_to_rotm(cq), cp, 30)
            detected.append({**record, 'world': xyz.tolist()})
        except ValueError as exc:
            log(f'  깊이 유효하지 않은 검출 제외: {record["class"]} {exc}')
    detected = suppress_cross_class(detected)
    # 진열대 3종(bulb_box/engine_oil/washer_fluid)도 탐지·기록한다 (이번 시험은 공구상자만 파지·반환)
    log('  트레이 스캔 탐지: ' + ', '.join(f'{d["class"]}({d["confidence"]:.2f}) @ {np.round(d["world"], 2).tolist()}' for d in detected))
    result['scan'] = {'iter': LOAD_IDX, 'detections': detected}
    (OUT / f'tray_scan_{LOAD_IDX}.json').write_text(json.dumps(detected, indent=2))
    # 적재 대상 선택: 아직 안 실은 공구상자(PENDING) 중 로봇에 가장 가까운 것. 진열대 3종은 탐지만 기록한다 (파지 미구현).
    z_rng = (float(table_z_guess) - 0.05, float(table_z_guess) + 0.50)
    cands_ = []
    for cls_ in PENDING:
        try:
            cands_.append(choose_target(detected, cls_, base_xy, z_range=z_rng))
        except ValueError:
            pass
    trash_ = [d for d in detected if d['class'] not in ('toolbox_A', 'toolbox_B') and float(d['confidence']) >= 0.35
              and z_rng[0] <= float(d['world'][2]) <= z_rng[1]]
    if trash_:
        log(f'  진열대 물품 {len(trash_)}개 탐지 ({[d["class"] for d in trash_]}) · 이번 단계는 파지 미구현이라 제외')
    if not cands_:
        if not LOADED:
            finish('scan_target_not_detected')
        raise _NothingToLoad()
    sel = min(cands_, key=lambda d: float(np.linalg.norm(np.asarray(d['world'][:2]) - np.asarray(base_xy))))
    args.item = sel['class']
    slot_name = args.item
    item_prim = ITEM_PRIMS[args.item]
    rb_item = resolve_rigid_body_path(item_prim)
    item_cfg = ITEM_CFGS[args.item]
    desk_xy = DESK_XY[args.item]
    result['item'] = args.item
    result['slot'] = slot_name
    # 사선 관측의 위치는 옆면 기준이라 오차가 있다. 이후 상공 깊이 CV 가 중심·방향을 정밀 보정한다.
    store_xy = np.asarray(sel['world'][:2], float)
    log(f'  스캔 선택 {args.item} conf {sel["confidence"]:.2f} → 파지 CV 기준 xy {np.round(store_xy, 3).tolist()}')
    p0_item, q0_item, _ = item_state()
    result['gt_item_init'] = p0_item.tolist()
if args.current_scene:
    # L/S 박스 시험과 같이 카메라의 광축을 수평 정면으로 정렬한다.
    # 파지 전 관측에서는 팔을 상자 위로 뻗지 않는다.
    home = np.deg2rad([0, -95, 130, 55, 90, 0])
    if not run('front_home', lambda: motion.goto_joints(home), 20):
        finish('front_home_failed')
    cam_path = f'{rprim}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
    cp, cq = world_pose(cam_path)
    tp, tq = world_pose(rcfg['tcp_prim'])
    tool_r = _quat_to_rotm(tq)
    rel_p = tool_r.T @ (np.asarray(cp) - np.asarray(tp))
    rel_r = tool_r.T @ _quat_to_rotm(cq)
    # 광축을 전방에서 25도 아래로 기울여 위에서 상자를 바라본다.
    tilt = math.radians(8.0 if args.waypoint_scan else 25.0)
    forward3 = np.append(fwd, 0.)
    up3 = np.array([0., 0., 1.])
    desired_cam = np.column_stack((np.append(-left, 0.), math.sin(tilt) * forward3 + math.cos(tilt) * up3,
                                   -math.cos(tilt) * forward3 + math.sin(tilt) * up3))
    desired_tool = desired_cam @ rel_r.T
    camera_pos = (np.array([*base_xy, 1.05]) + np.append(fwd * 0.30, 0.) if args.waypoint_scan
                  else np.array([*store_xy, table_z_guess + 0.55]) - np.append(fwd * 0.55, 0.))
    front_pos = camera_pos - desired_tool @ rel_p
    front_q = _rotm_to_quat(desired_tool)
    if _iter == 0:   # 정면 관측·스캔 영상은 첫 대상에서만 (이후 대상은 같은 검출 결과 재사용)
        base_pose = world_pose(motion.base)
        motion.ik.set_robot_base_pose(*base_pose)
        tool_q = q_mul(front_q, q_inv(motion.tcp_rotation))
        tool_pos = front_pos - q_rot(tool_q, motion.tcp_offset)
        # J1은 0으로 고정하고 나머지 다섯 축으로 광축·높이·전방 거리를 푼다.
        # 카메라의 좌우 위치는 고정하지 않아 손목 장착 오프셋을 흡수한다.
        solutions = []
        axes = np.array([np.append(fwd, 0.), [0., 0., 1.]])
        for shoulder, elbow, wrist in [(-75, 95, -90), (-95, 130, 0), (-65, 68, -22), (-70, 80, 0)]:
            q = np.deg2rad([0, shoulder, elbow, -110, -90, wrist]).astype(float)
            for _ in range(120):
                err, _, _ = motion._pose_error(q, front_pos, front_q)
                e = np.r_[axes @ err[:3], err[3:]]
                if np.linalg.norm(e[:2]) < 0.012 and np.linalg.norm(e[2:]) < 0.05:
                    break
                jac = np.empty((5, 5))
                for j in range(1, 6):
                    q1 = q.copy(); q1[j] += 1e-5
                    e1, _, _ = motion._pose_error(q1, front_pos, front_q)
                    jac[:, j - 1] = (np.r_[axes @ e1[:3], e1[3:]] - e) / 1e-5
                q[1:] -= jac.T @ np.linalg.solve(jac @ jac.T + 0.01 ** 2 * np.eye(5), e)
                q[1:] = np.clip(q[1:], motion.limits[motion.arm][1:, 0], motion.limits[motion.arm][1:, 1])
            if np.linalg.norm(e[:2]) < 0.012 and np.linalg.norm(e[2:]) < 0.05 and motion._within_limits(motion.arm, q):
                limits = motion.limits[motion.arm]
                for j in range(1, 6):
                    equivalent = [q[j] + 2 * math.pi * k for k in range(-2, 3)
                                  if limits[j, 0] <= q[j] + 2 * math.pi * k <= limits[j, 1]]
                    q[j] = min(equivalent, key=lambda angle: abs(angle - home[j]))
                solutions.append(q.copy())
        if not solutions:
            finish('front_observe_no_ik')
        # 어깨를 뒤로 접는 기존 HOME 분기를 우선한다.
        solution = min(solutions, key=lambda q: 4.0 * abs(q[1] - home[1]) + np.linalg.norm(q[2:] - home[2:]))
        log(f'정면 관측 IK J1={math.degrees(solution[0]):.1f}° · 후보 {len(solutions)}개')
        log(f'정면 관측 목표 관절(deg)={np.round(np.rad2deg(solution), 1).tolist()}')
        if not run('front_observe', lambda: motion.goto_joints(solution), 20):
            log(f'정면 관측 실제 관절(deg)={np.round(np.rad2deg(motion._positions(motion.arm)), 1).tolist()}')
            finish('front_observe_unreachable')
        rp_front = rep.create.render_product(cam_path, (640, 480))
        ann_front = rep.AnnotatorRegistry.get_annotator('rgb')
        ann_front.attach([rp_front])
        ann_front_depth = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        ann_front_depth.attach([rp_front])
        for _ in range(6):
            step(1, render=True)
        front_rgb = np.asarray(ann_front.get_data())
        if front_rgb.size == 0:
            finish('front_camera_empty')
        image_path = OUT / 'front_rgb.png'
        Image.fromarray(front_rgb[..., :3].astype(np.uint8)).save(image_path)
    if args.waypoint_scan:
        from scan_geometry import project_mask_center, choose_target, approach_goal
        from leader_follower_ctrl import MecanumFormationDriver, RIDGEBACK_WHEEL_NAMES
        if _iter == 0:   # 스캔·추론은 첫 대상에서만
            front_depth = np.asarray(ann_front_depth.get_data(), np.float32)
            if front_depth.shape != front_rgb.shape[:2]:
                finish('scan_depth_invalid')
            np.save(OUT / 'front_depth.npy', front_depth)
            scan_dir = OUT / 'scan_detections'
            clean_env = os.environ.copy()
            for key in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH', 'LD_PRELOAD', 'PYTHONNOUSERSITE'):
                clean_env.pop(key, None)
            try:
                subprocess.run([args.vision_python, str(HERE / 'scan_inference.py'), '--image', str(image_path),
                                '--weights', args.vision_weights, '--output', str(scan_dir)],
                               capture_output=True, text=True, timeout=60, check=True, env=clean_env)
                records = json.loads((scan_dir / 'detections.json').read_text())
            except (OSError, subprocess.SubprocessError, ValueError) as exc:
                log(f'웨이포인트 추론 오류: {exc}; stderr={getattr(exc, "stderr", "")}')
                finish('scan_inference_error')
            camera_prim = UsdGeom.Camera(stage.GetPrimAtPath(cam_path))
            focal = 640 * float(camera_prim.GetFocalLengthAttr().Get()) / float(camera_prim.GetHorizontalApertureAttr().Get())
            cp, cq = world_pose(cam_path)
            detected = []
            for record in records:
                try:
                    xyz = project_mask_center(np.load(scan_dir / record['mask']), front_depth, focal, focal, 320., 240.,
                                              _quat_to_rotm(cq), cp, int(wp['min_depth_pixels']))
                    detected.append({**record, 'world': xyz.tolist()})
                except ValueError as exc:
                    log(f'깊이 유효하지 않은 검출 제외: {record} {exc}')
            log(f'웨이포인트 개별 검출: {detected}')
            (OUT / 'scan_world.json').write_text(json.dumps(detected, indent=2))
        try:
            selected = choose_target(detected, args.item, base_xy)
        except ValueError:
            finish('scan_target_not_detected')
        # 정면 깊이는 상자 앞면이다. 110 mm 몸통의 중심을 향해 절반 보정한다.
        store_xy = np.asarray(selected['world'][:2]) + fwd * 0.055
        goal = approach_goal(store_xy, yaw_r, float(wp['approach_standoff_m']))
        log(f'선택={selected} · 목표 상자 중심={store_xy.tolist()} · 임시 접근 목표={goal}')
        if not run('drive_home', lambda: motion.goto_joints(home), 20):
            finish('drive_home_failed')
        names = list(motion.robot.dof_names)
        wheels = np.array([names.index(w) for w in RIDGEBACK_WHEEL_NAMES], np.int32)
        driver = MecanumFormationDriver(goal[:2], goal[2], v_max=0.25, w_max=0.35, pos_tol_m=0.04)
        start_drive = sim_t[0]
        arrived = False
        while sim_t[0] - start_drive < 90:
            bp, bq = world_pose(f'{rprim}/base_link')
            rot = _quat_to_rotm(bq)
            heading = math.atan2(rot[1, 0], rot[0, 0])
            rates, arrived, dist, dyaw = driver.compute(np.asarray(bp[:2]), heading)
            motion.robot.set_dof_velocity_targets(rates, dof_indices=wheels)
            if arrived:
                break
            step()
        motion.robot.set_dof_velocity_targets(np.zeros(4), dof_indices=wheels)
        log(f'접근 주행: arrived={arrived} 거리오차={dist:.3f} m yaw오차={math.degrees(dyaw):.1f}°')
        if not arrived:
            finish('approach_drive_timeout')
        step(120)
        # 판정용 prim만 선택한다. 위 목표와 파지 계획에는 GT를 사용하지 않는다.
        choices = [f'/World/Toolboxes/ToolBox_{args.item[-1]}{i}' for i in (1, 2)]
        actual = min(choices, key=lambda p: np.linalg.norm(np.asarray(world_pose(p)[0][:2]) - store_xy))
        if np.linalg.norm(np.asarray(world_pose(actual)[0][:2]) - store_xy) > 0.40:
            finish('selected_item_not_associated_for_validation')
        item_prim = actual
        rb_item = resolve_rigid_body_path(item_prim)
        p0_item, q0_item, _ = item_state()
        result['gt_item_init'] = p0_item.tolist()
        result['scan_selected'] = selected
        result['approach_goal'] = goal
        log(f'주행 완료 · 파지 CV 기준 위치 {store_xy.tolist()} · 판정 prim {actual}')
    else:
     script = ('import json,sys; from ultralytics import YOLO; '
              'm=YOLO(sys.argv[1]); r=m.predict(sys.argv[2],conf=0.15,verbose=False)[0]; '
              'ids=[] if r.boxes is None else [m.names[int(x)] for x in r.boxes.cls]; '
              'print(json.dumps(ids))')
     try:
        clean_env = os.environ.copy()
        for key in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH', 'LD_PRELOAD', 'PYTHONNOUSERSITE'):
            clean_env.pop(key, None)
        proc = subprocess.run([args.vision_python, '-c', script, args.vision_weights, str(image_path)],
                              capture_output=True, text=True, timeout=60, check=True, env=clean_env)
        classes = json.loads(proc.stdout.strip().splitlines()[-1])
     except (OSError, subprocess.SubprocessError, ValueError, IndexError) as exc:
        log(f'정면 인식 오류: {exc}')
        if isinstance(exc, subprocess.CalledProcessError):
            log(f'인식 stderr: {exc.stderr}')
        finish('front_detection_error')
     log(f'정면 인식: {classes}')
     if args.item not in classes:
         finish('front_target_not_detected')
    if not args.attempt_pick:
        finish('front_detected_pick_path_not_validated')
if not run('table_clear', lambda: motion.goto_joints(_TABLE_CLEAR_Q), 20):
    finish('table_clear_failed')
obs_pos = np.array([store_xy[0], store_xy[1], table_z_guess + 0.55]) - np.append(fwd * 0.12, 0)
p_tc, q_tc = world_pose(rcfg['tcp_prim'])
log(f'table_clear TCP={np.round(p_tc, 3).tolist()} q={np.round(q_tc, 3).tolist()} · down_q={np.round(down_q, 3).tolist()} '
    f'reach(down_q)={motion.can_reach(obs_pos, down_q)} reach(q_tc)={motion.can_reach(obs_pos, np.array(q_tc))}')
if not motion.can_reach(obs_pos, down_q) and motion.can_reach(obs_pos, np.array(q_tc)):
    down_q = np.array(q_tc, float)
if not run('observe', lambda: motion.goto(obs_pos, down_q), 20):
    finish('observe_unreachable')
step(30)

cam_path = f'{rprim}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
cam_prim = stage.GetPrimAtPath(cam_path)
if not cam_prim.IsValid():
    cands = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(rprim)) if p.IsA(UsdGeom.Camera)]
    log(f'카메라 후보: {cands}')
    cam_path = next((c for c in cands if 'Color' in c), cands[0] if cands else None)
    cam_prim = stage.GetPrimAtPath(cam_path)
W, H = args.res
rp = rep.create.render_product(cam_path, (W, H))
ann_d = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
ann_c = rep.AnnotatorRegistry.get_annotator('rgb')
ann_d.attach([rp])
ann_c.attach([rp])
for _ in range(6):
    step(1, render=True)
depth = np.asarray(ann_d.get_data(), np.float32)
rgb = np.asarray(ann_c.get_data())
if depth.size == 0:
    finish('no_depth')
Image.fromarray(rgb[..., :3].astype(np.uint8)).save(OUT / 'wrist_rgb.png')

cam = UsdGeom.Camera(cam_prim)
fl = cam.GetFocalLengthAttr().Get()
hap = cam.GetHorizontalApertureAttr().Get()
fx = W * fl / hap
fy_ = fx
cxp, cyp = W / 2.0, H / 2.0
M = UsdGeom.Xformable(cam_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
Rc = np.array([[M[i][j] for j in range(3)] for i in range(3)]).T   # 열 = 카메라 축 (USD 행벡터 규약)
tc = np.array(M.ExtractTranslation(), float)
uu, vv = np.meshgrid(np.arange(W), np.arange(H))
ok = np.isfinite(depth) & (depth > 0.30) & (depth < 3.0)          # 0.30 m 이내 = 자기 손가락
zc = depth[ok]
xc = (uu[ok] - cxp) / fx * zc
yc = (vv[ok] - cyp) / fy_ * zc
pc_cam = np.stack([xc, -yc, -zc], 1)                     # USD 카메라: -Z 시선 · +Y 위
Rn = Rc / np.linalg.norm(Rc, axis=0)
pts = pc_cam @ Rn.T + tc

# ── 2) CV: 테이블 평면 · 높이층 · 손잡이 바 ────────────────────────────
near = np.linalg.norm(pts[:, :2] - store_xy, axis=1) < 0.40
P = pts[near]
hz, edges = np.histogram(P[:, 2], bins=np.arange(0.3, 1.6, 0.005))
z_table = float(edges[np.argmax(hz)] + 0.0025)            # 가장 많은 층 = 테이블 상판
obj = P[(P[:, 2] > z_table + 0.02) & (P[:, 2] < z_table + 0.45)]   # 공구상자 높이 범위
if len(obj) < 200:
    finish(f'cv_no_object (n={len(obj)})')
# 연결: 보관 위치에 가장 가까운 덩어리 (xy 격자 연결 성분)
g = 0.01
ij = np.floor(obj[:, :2] / g).astype(int)
cells = {}
for k, c in enumerate(map(tuple, ij)):
    cells.setdefault(c, []).append(k)
seed = min(cells, key=lambda c: np.linalg.norm((np.array(c) + 0.5) * g - store_xy))
comp, stack = {seed}, [seed]
while stack:
    c = stack.pop()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            n = (c[0] + dx, c[1] + dy)
            if n in cells and n not in comp:
                comp.add(n)
                stack.append(n)
obj = obj[[k for c in comp for k in cells[c]]]
hz, edges = np.histogram(obj[:, 2], bins=np.arange(z_table, obj[:, 2].max() + 0.01, 0.005))
z_top = float(np.percentile(obj[:, 2], 99.5))
if args.body_grasp:
    # 상자 윗면(최상단 6 mm 층)의 양 끝 중점 → 몸통 중심·긴 축 (손잡이 없음)
    bar = obj[obj[:, 2] > z_top - 0.006]
    if len(bar) < 30:
        finish(f'cv_no_body_top (n={len(bar)})')
    c0_ = bar[:, :2].mean(0)
    evals, evecs = np.linalg.eigh(np.cov((bar[:, :2] - c0_).T))
    u_bar = evecs[:, 1]
    pa_ = (bar[:, :2] - c0_) @ u_bar
    pp_ = (bar[:, :2] - c0_) @ evecs[:, 0]
    bar_len = float(np.percentile(pa_, 99) - np.percentile(pa_, 1))
    bar_wid = float(np.percentile(pp_, 99) - np.percentile(pp_, 1))
    cv_center_raw = c0_.copy()
    c_bar = c0_ + u_bar * float(np.percentile(pa_, 99) + np.percentile(pa_, 1)) / 2 + evecs[:, 0] * float(np.percentile(pp_, 99) + np.percentile(pp_, 1)) / 2
    top_band = bar
    bar_wid_top = bar_wid
    z_shell = z_top
else:
    # 몸통 윗면 = 바 높이보다 4 cm 이상 낮은 층 중 점이 가장 많은 층
    lower = edges[:-1] < z_top - 0.04
    z_shell = float(edges[:-1][lower][np.argmax(hz[lower])] + 0.0025)
    bar = obj[obj[:, 2] > z_shell + 0.5 * (z_top - z_shell)]
    if len(bar) < 30:
        finish(f'cv_no_handle (n={len(bar)})')
    c_bar = bar[:, :2].mean(0)
    evals, evecs = np.linalg.eigh(np.cov((bar[:, :2] - c_bar).T))
    u_bar = evecs[:, 1]
    proj = (bar[:, :2] - c_bar) @ u_bar
    bar_len = float(np.percentile(proj, 99) - np.percentile(proj, 1))
    c_bar = c_bar + u_bar * float(np.percentile(proj, 99) + np.percentile(proj, 1)) / 2   # 평균 대신 양 끝 중점 (점 밀도 치우침 제거)
    bar_wid = float(np.ptp((bar[:, :2] - c_bar) @ evecs[:, 0]))
    # 바 중심 재계산: 윗면 층(최상단 7 mm)만 사용 → 손잡이 기둥 윗면(바보다 낮고 y 폭이 넓음)과 카메라 쪽 옆면 점이 중심을 한쪽으로 끌지 않게 함
    top_band = bar[bar[:, 2] > z_top - 0.007]
    cv_center_raw = c_bar.copy()
    if len(top_band) >= 30:
        n_perp = evecs[:, 0]
        pa = (top_band[:, :2] - c_bar) @ u_bar
        pp = (top_band[:, :2] - c_bar) @ n_perp
        c_bar = c_bar + u_bar * float(np.percentile(pa, 99) + np.percentile(pa, 1)) / 2 + n_perp * float(np.percentile(pp, 99) + np.percentile(pp, 1)) / 2
        bar_wid_top = float(np.percentile(pp, 99) - np.percentile(pp, 1))
    else:
        bar_wid_top = float('nan')
body = obj[obj[:, 2] < z_shell + 0.01]
body_c = body[:, :2].mean(0) if len(body) else c_bar
z_hook = z_shell + args.hook_frac * (z_top - z_shell)
cv = {'z_table': z_table, 'z_shell_top': z_shell, 'z_bar_top': z_top, 'bar_center_xy': c_bar.tolist(),
      'bar_axis_xy': u_bar.tolist(), 'bar_len': bar_len, 'bar_width': bar_wid, 'z_hook': z_hook,
      'window_h_est': z_top - z_shell - bar_wid, 'n_obj': int(len(obj)), 'n_bar': int(len(bar)),
      'body_center_xy': body_c.tolist(), 'bar_center_raw_xy': cv_center_raw.tolist(), 'bar_width_top': bar_wid_top, 'n_top': int(len(top_band))}
result['cv'] = cv
_pg, _qg, _ = item_state()
_xg = _quat_to_rotm(_qg)[:2, 0]
_yaw_gt = math.degrees(math.atan2(_xg[1], _xg[0])) % 180
_yaw_cv = math.degrees(math.atan2(u_bar[1], u_bar[0])) % 180
_dy = (_yaw_cv - _yaw_gt + 90) % 180 - 90
_gc = result['cv_gt_check'] = {'yaw_err_deg': _dy, 'center_err_mm': [float((c_bar[0] - _pg[0]) * 1000), float((c_bar[1] - _pg[1]) * 1000)],
                  'width_cv_mm': float(bar_wid_top * 1000) if bar_wid_top == bar_wid_top else None, 'len_cv_mm': float(bar_len * 1000)}
log(f'CV 검증(GT 비교): yaw 오차 {_dy:+.2f}° · 중심 오차 x{_gc["center_err_mm"][0]:+.1f} y{_gc["center_err_mm"][1]:+.1f} mm · CV 폭 {_gc["width_cv_mm"]} 길이 {_gc["len_cv_mm"]:.0f} mm')
log('CV: ' + ', '.join(f'{k}={np.round(v, 3).tolist() if isinstance(v, list) else round(v, 3)}' for k, v in cv.items()))
try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
    ax[0].scatter(obj[:, 0], obj[:, 1], c=obj[:, 2], s=1, cmap='viridis')
    ax[0].scatter(bar[:, 0], bar[:, 1], s=1, c='r', label=f'bar n={len(bar)}')
    ax[0].plot(*np.array([c_bar - u_bar * bar_len / 2, c_bar + u_bar * bar_len / 2]).T, 'k-', lw=2)
    ax[0].set_aspect('equal'); ax[0].set_title('top-view points (world xy, m)'); ax[0].legend()
    ax[1].hist(obj[:, 2] - z_table, bins=60)
    for z, lab, col in ((z_shell, 'shell top', 'tab:green'), (z_top, 'bar top', 'tab:red'), (z_hook, 'hook', 'k')):
        ax[1].axvline(z - z_table, ls='--', color=col, label=lab)
    ax[1].set_xlabel('height above table (m)'); ax[1].set_ylabel('points'); ax[1].legend()
    fig.tight_layout(); fig.savefig(OUT / 'cv_handle.png', dpi=110); plt.close(fig)
except Exception as exc:  # noqa: BLE001
    log(f'plot skipped: {exc}')

# ── 5) 판정 ──────────────────────────────────────────────────────────────
def judge(released_ok):
    pf, qf, tf = item_state()
    Ri = _quat_to_rotm(qf)
    yaw_err = math.degrees(math.acos(min(1.0, abs(float(np.dot(Ri[:2, 0] / np.linalg.norm(Ri[:2, 0]), slot_x[:2] / np.linalg.norm(slot_x[:2])))))))
    xy_err = float(np.linalg.norm(pf[:2] - sp[:2]))
    z_err = float(pf[2] - z_slot)                            # 상자 원점 = 바닥 중앙
    final = {'item': pf.tolist(), 'slot_center': sp.tolist(), 'xy_err_m': xy_err, 'z_err_m': z_err,
             'tilt_deg': tf, 'yaw_err_deg': yaw_err}
    if occ_prim:
        po = np.array(world_pose(resolve_rigid_body_path(occ_prim))[0])
        so = np.array(world_pose(slots[args.occupied])[0])
        final['neighbour_shift_m'] = float(np.linalg.norm(po - so - np.array([0, 0, 0])) )
        log(f'이웃 상자 변위 {final["neighbour_shift_m"]:.3f} m')
    result['final'] = final
    log(f'final: xy오차 {xy_err:.3f} m · z오차 {z_err:.3f} m · 기울기 {tf:.1f}° · yaw오차 {yaw_err:.1f}°')
    for vname, (eye, at) in {
        'iso': (chassis_c + np.array([1.4, 1.4, 1.6]), chassis_c + np.array([0, 0, 0.6])),
        'top': (sp + np.array([0.001, 0, 1.6]), sp),
    }.items():
        try:
            cam_p = f'/World/hook_cam_{vname}'
            c = UsdGeom.Camera.Define(stage, cam_p)
            c.CreateFocalLengthAttr(18.0)
            from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
            rp2 = rep.create.render_product(cam_p, (1024, 640))
            set_camera_view(eye=list(map(float, eye)), target=list(map(float, at)), camera_prim_path=cam_p)
            a2n = rep.AnnotatorRegistry.get_annotator('rgb')
            a2n.attach([rp2])
            for _ in range(8):
                step(1, render=True)
            Image.fromarray(np.asarray(a2n.get_data())[..., :3].astype(np.uint8)).save(OUT / f'final_{vname}.png')
        except Exception as exc:  # noqa: BLE001
            log(f'capture {vname} skipped: {exc}')
    result['released'] = released_ok
    if not released_ok:
        finish('retreat_failed')
    if xy_err > 0.03:
        finish('placed_off_center')
    if tf > 5.0:
        finish('placed_tilted')
    if abs(z_err) > 0.015:
        finish('not_seated')
    finish(None)

# ── 위에서 집기 (--topdown) ─────────────────────────────────────────────
if args.topdown:
    z_top_cv = result['cv']['z_bar_top']
    bar_ctr = np.array([c_bar[0], c_bar[1], z_top_cv - (args.body_grip_depth if args.body_grasp else 0.5 * args.bar_thick)])
    GT_Z = float(bar_ctr[2] - p0_item[2])                                          # 상자 로컬 좌표에서 잡는 점의 높이 (진단용 GT)
    if args.body_grasp:
        log(f'몸통 잡기: 윗면 z {z_top_cv:.3f} · 닫힌 패드 중심 목표 z {bar_ctr[2] + args.td_up:.3f} (윗면 -{args.body_grip_depth * 1000:.0f} mm) · CV 폭 {result["cv"]["bar_width"] * 1000:.0f} mm 길이 {result["cv"]["bar_len"] * 1000:.0f} mm')
    n_b = np.array([-u_bar[1], u_bar[0]])                                  # 바에 수직 (수평) = 닫힘축 후보
    app_l, close_l, _o_l, _o_r = tcp_frame_vectors()                         # (패드 프림 원점은 패드 상자 중심이 아님 → 아래에서 상자 중심 사용)
    B_t = np.column_stack([app_l, close_l, np.cross(app_l, close_l)])
    _g_l, _g_r = pad_geometry('left'), pad_geometry('right')

    def pad_centers_tcp():
        p_t_, q_t_ = world_pose(rcfg['tcp_prim'])
        R_t_ = _quat_to_rotm(q_t_)
        return [R_t_.T @ (pad_world(g_)[0] - np.array(p_t_)) for g_ in (_g_l, _g_r)]

    pad_l, pad_r = pad_centers_tcp()
    mid_open = 0.5 * (pad_l + pad_r)
    log(f'  패드 상자 크기 {[round(_g_l[k], 3) for k in ("L_in", "L_tip", "L_w")]} · 원점→상자 중심 TCP 프레임 차이 '
        f'{np.round(mid_open - 0.5 * (_o_l + _o_r), 3).tolist()} (접근축 {float(np.dot(mid_open - 0.5 * (_o_l + _o_r), app_l)):+.3f})')

    def td_quat(psi):
        aw = np.array([0.0, 0.0, -1.0])
        c_w = np.array([math.cos(psi), math.sin(psi), 0.0])
        return _rotm_to_quat(np.column_stack([aw, c_w, np.cross(aw, c_w)]) @ B_t.T)

    def td_tcp(Pmid, psi, mid_l):
        q = td_quat(psi)
        return np.asarray(Pmid, float) - _quat_to_rotm(q) @ mid_l, q

    psi0 = None
    # 닫힘축 후보는 π 만큼 다른 두 가지(그리퍼 좌우 대칭)다. 둘 다 도달 가능하면 현재 손목(닫힘축 방위)에 가까운 쪽을 골라 손목을 덜 돌린다.
    _pl_now, _pr_now = pad_centers_tcp()
    _p_t0, _q_t0 = world_pose(rcfg['tcp_prim'])
    _R_t0 = _quat_to_rotm(_q_t0)
    _close_now = _R_t0 @ (_pr_now - _pl_now)
    _psi_now = math.atan2(_close_now[1], _close_now[0])
    _cands = [math.atan2(n_b[1], n_b[0]), math.atan2(-n_b[1], -n_b[0])]
    _cands.sort(key=lambda c_: abs((c_ - _psi_now + math.pi) % (2 * math.pi) - math.pi))
    for cand in _cands:
        pts = [bar_ctr + np.array([0, 0, 0.22]), bar_ctr + np.array([0, 0, args.td_up + args.td_dz + 0.0]),
               bar_ctr + np.array([0, 0, args.td_up + args.lift])]
        if all(motion.can_reach(*td_tcp(P, cand, mid_open)) for P in pts):
            psi0 = cand
            break
    if psi0 is None:
        psi0 = math.atan2(n_b[1], n_b[0])
        log('WARN 위에서 집기 IK 사전확인 실패 · 그대로 시도')
    if REC['on'] and args.record_close:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=list(map(float, bar_ctr + np.array([0.45, 0.40, 0.22]))), target=list(map(float, bar_ctr + np.array([0, 0.0, 0.04]))),
                        camera_prim_path='/World/hook_cam_rec')
    result['topdown_plan'] = {'psi0_deg': math.degrees(psi0), 'bar_center': bar_ctr.tolist()}
    log(f'위에서 집기: 바 중심 {np.round(bar_ctr, 3).tolist()} · 닫힘축 방위 {math.degrees(psi0):.0f}°')
    try:
        log('  IK 프레임: ' + ','.join(motion.ik.get_all_frame_names()))
    except Exception as exc:  # noqa: BLE001
        log(f'  IK 프레임 조회 실패: {exc}')
    log(f'  현재 관절(deg): {np.round(np.rad2deg(motion._positions(motion.arm)), 0).tolist()}')
    def td_ik_elbow_up(pos, quat):
        """팔꿈치가 위·로봇 쪽으로 가는 해(관절3 > 0, 관절5 > 0)를 로컬 풀이기로 직접 푼다 (TCP 자세 기준)."""
        quat = np.asarray(quat, float) / np.linalg.norm(quat)
        base = world_pose(motion.base)
        motion.ik.set_robot_base_pose(*base)
        q_now = np.array(motion._positions(motion.arm), float)
        sols = []
        for q2 in (-100, -82, -65):
            for q3 in (30, 44, 60):
                for q6d in (np.rad2deg(q_now[5]), 0.0, 90.0, -90.0, 180.0):
                    sd = np.deg2rad([np.rad2deg(q_now[0]), q2, q3, 90 - q2 - q3, 90.0, q6d])
                    sol, res = motion._solve_local(sd, np.asarray(pos, float), quat, iters=150)
                    if res[0] < 0.002 and res[1] < 0.02 and motion._within_limits(motion.arm, sol) and sol[2] > 0.1 and sol[4] > 0.5:
                        sols.append((np.asarray(sol, float), res))
        log(f'  위쪽 해 후보 {len(sols)}개')
        if not sols:
            return None
        return min(sols, key=lambda t: float(np.max(np.abs(t[0] - q_now))))[0]

    if args.probe_pad:
        for pr_ in Usd.PrimRange(stage.GetPrimAtPath(item_prim), Usd.TraverseInstanceProxies()):
            if pr_.HasAPI(UsdPhysics.CollisionAPI) or pr_.GetName() in ('GripBar',):
                ma = UsdPhysics.MeshCollisionAPI(pr_)
                log(f'  [probe] {pr_.GetPath()} type={pr_.GetTypeName()} collEnabled={UsdPhysics.CollisionAPI(pr_).GetCollisionEnabledAttr().Get()} '
                    f'approx={ma.GetApproximationAttr().Get() if ma else None} filtered={[str(t) for t in UsdPhysics.FilteredPairsAPI(pr_).GetFilteredPairsRel().GetTargets()] if pr_.HasAPI(UsdPhysics.FilteredPairsAPI) else None}')
        def mat_info(pr_):
            try:
                m_ = UsdShade.MaterialBindingAPI(pr_).ComputeBoundMaterial('physics')[0]
                if not m_ or not m_.GetPrim().IsValid():
                    m_ = UsdShade.MaterialBindingAPI(pr_).ComputeBoundMaterial()[0]
                if not m_ or not m_.GetPrim().IsValid():
                    return 'material 없음(기본값)'
                mp_ = m_.GetPrim()
                ma_ = UsdPhysics.MaterialAPI(mp_)
                from pxr import PhysxSchema as _PS
                px_ = _PS.PhysxMaterialAPI(mp_)
                return (f'{mp_.GetPath()} static={ma_.GetStaticFrictionAttr().Get() if ma_ else None} dyn={ma_.GetDynamicFrictionAttr().Get() if ma_ else None} '
                        f'combine={px_.GetFrictionCombineModeAttr().Get() if px_ else None} compliantK={px_.GetCompliantContactStiffnessAttr().Get() if px_ else None}')
            except Exception as exc:  # noqa: BLE001
                return f'조회실패 {exc}'

        log(f'  [probe-mat] GripBar: {mat_info(stage.GetPrimAtPath(item_prim + "/GripBar"))}')
        log(f'  [probe-mat] Shell: {mat_info(stage.GetPrimAtPath(item_prim + "/Shell"))}')
        for sd_ in ('left', 'right'):
            pad_ = stage.GetPrimAtPath(f'{rprim}/gripper_{sd_}_inner_finger_pad')
            for pr_ in Usd.PrimRange(pad_, Usd.TraverseInstanceProxies()):
                if pr_.HasAPI(UsdPhysics.CollisionAPI):
                    log(f'  [probe-mat] {sd_} {pr_.GetName()}: {mat_info(pr_)}')
            for pr_ in Usd.PrimRange(pad_, Usd.TraverseInstanceProxies()):
                if pr_.HasAPI(UsdPhysics.CollisionAPI):
                    ma = UsdPhysics.MeshCollisionAPI(pr_)
                    log(f'  [probe] {pr_.GetPath()} type={pr_.GetTypeName()} collEnabled={UsdPhysics.CollisionAPI(pr_).GetCollisionEnabledAttr().Get()} '
                        f'approx={ma.GetApproximationAttr().Get() if ma else None}')
            fp_ = UsdPhysics.FilteredPairsAPI(pad_) if pad_.HasAPI(UsdPhysics.FilteredPairsAPI) else None
            log(f'  [probe] {sd_} pad filteredPairs={[str(t) for t in fp_.GetFilteredPairsRel().GetTargets()][:6] if fp_ else None}')
    if args.probe_pad:
        n_fp = 0
        for pr_ in stage.Traverse():
            if pr_.HasAPI(UsdPhysics.FilteredPairsAPI):
                tg_ = [str(t) for t in UsdPhysics.FilteredPairsAPI(pr_).GetFilteredPairsRel().GetTargets()]
                n_fp += 1
                if any(('items' in t or 'toolbox' in t.lower()) for t in tg_) or 'toolbox' in str(pr_.GetPath()).lower() or '/items/' in str(pr_.GetPath()):
                    log(f'  [probe-fp] {pr_.GetPath()} -> {tg_[:6]}')
        log(f'  [probe-fp] FilteredPairs 보유 prim 총 {n_fp}개')
        for pr_ in stage.Traverse():
            if pr_.HasAPI(UsdPhysics.CollisionAPI) and pr_.HasAttribute('physxCollision:collisionGroup'):
                log(f'  [probe-cg] {pr_.GetPath()}')
        cg_ = [str(pr_.GetPath()) for pr_ in stage.Traverse() if pr_.IsA(UsdPhysics.CollisionGroup)]
        log(f'  [probe-cg] CollisionGroup prim: {cg_[:6]}')
    P_open = bar_ctr + np.array([0, 0, args.td_up + args.td_dz])           # 열린 패드 중심 (닫히며 td_dz 만큼 내려감)
    for name, P, to in (('td_pre_high', bar_ctr + np.array([0, 0, 0.24]), 25), ('td_pre', P_open + np.array([0, 0, 0.10]), 15),
                        ('td_down', P_open, 15)):
        pos, q = td_tcp(P, psi0, mid_open)
        if name == 'td_pre_high' and args.elbow_up:
            sol_up = td_ik_elbow_up(pos, q)
            log(f'  팔꿈치 위쪽 해: {None if sol_up is None else np.round(np.rad2deg(sol_up), 0).tolist()}')
            if sol_up is not None:
                run('td_pre_high_joint', lambda sol_up=sol_up: motion.goto_joints(sol_up), 30)
        if not run(name, lambda pos=pos, q=q: motion.goto(pos, q), to):
            finish(f'{name}_failed')
        p_c, _, t_c = item_state()
        log(f'  [{name}] 관절(deg): {np.round(np.rad2deg(motion._positions(motion.arm)), 0).tolist()}')
        lk = {}
        for pr_ in Usd.PrimRange(stage.GetPrimAtPath(rprim)):
            nm_ = pr_.GetName()
            if nm_.endswith('_link') and any(k in nm_ for k in ('shoulder', 'upper_arm', 'forearm', 'wrist')) and nm_ not in lk:
                lk[nm_] = np.array(world_pose(str(pr_.GetPath()))[0])
        log(f'  [{name}] 상자 이동 {np.round(p_c - p0_item, 3).tolist()} 기울기 {t_c:.1f}° · 링크-바 거리(m) '
            + ' '.join(f'{k.replace("_link", "")}={np.linalg.norm(v - bar_ctr):.2f}/z{v[2] - bar_ctr[2]:+.2f}' for k, v in lk.items()))
    step(60)
    def gt_report(tag):
        _pi, _qi = world_pose(rb_item)
        _bar_gt = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
        _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
        _cw = (_pr - _pl) / np.linalg.norm(_pr - _pl)
        log(f'  [GT {tag}] 패드 중심 간격 {np.linalg.norm(_pr - _pl) * 1000:.0f} mm · 바→왼패드 {np.dot(_bar_gt - _pl, _cw) * 1000:+.0f} mm · '
            f'오른패드→바 {np.dot(_pr - _bar_gt, _cw) * 1000:+.0f} mm · 높이차(바-패드중심) {(_bar_gt[2] - 0.5 * (_pl[2] + _pr[2])) * 1000:+.0f} mm · '
            f'바축 {np.dot(_bar_gt - 0.5 * (_pl + _pr), np.append(u_bar, 0.0)) * 1000:+.0f} mm · 닫힘축 z차 {(_pr[2] - _pl[2]) * 1000:+.1f} mm')

    def bbox_report(tag):
        bc_ = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=False)
        out = []
        for nm_, path_ in (('바', f'{item_prim}/GripBar'), ('왼패드', f'{RP}/gripper_left_inner_finger_pad/collisions/mesh_0/box'),
                           ('오른패드', f'{RP}/gripper_right_inner_finger_pad/collisions/mesh_0/box')):
            pr_ = stage.GetPrimAtPath(path_)
            if not pr_.IsValid():
                out.append(f'{nm_}: 없음')
                continue
            r_ = bc_.ComputeWorldBound(pr_).ComputeAlignedRange()
            lo_, hi_ = np.array(r_.GetMin()), np.array(r_.GetMax())
            out.append(f'{nm_} 중심 {np.round((lo_ + hi_) / 2, 3).tolist()} 크기 {np.round((hi_ - lo_) * 1000, 0).tolist()} mm')
        log(f'  [BBOX {tag}] ' + ' | '.join(out))

    bbox_report('닫기 전')
    def eff_str():
        try:
            e_ = motion.robot.get_measured_joint_efforts(joint_indices=motion.finger)
            e_ = np.asarray(e_.numpy() if hasattr(e_, 'numpy') else e_).reshape(-1)
            return str(np.round(e_[:2], 1).tolist())
        except Exception as exc:  # noqa: BLE001
            return f'n/a({type(exc).__name__})'

    gt_report('닫기 전')
    _cnt = [0]
    _both = [0]

    def clamp_fn():
        if args.current_scene or args.return_to_shelf:
            left_force = sum(v for k, v in CF['f'].items() if k.startswith('Lpad:'))
            right_force = sum(v for k, v in CF['f'].items() if k.startswith('Rpad:'))
            _both[0] = _both[0] + 1 if left_force > 5.0 and right_force > 5.0 else 0
            if _both[0] >= 2:
                current = motion._positions(motion.finger).astype(float).copy()
                motion._finger_direct(current)
                motion.grip_hold = float(current[0])
                motion._gripping = True
                log(f'양쪽 패드 접촉에서 닫힘 정지: 각도 {math.degrees(current[0]):.2f}° · 접촉력 {left_force:.1f}/{right_force:.1f} N')
                return 'done'
        r_ = motion.gripper(True)
        if (args.current_scene or args.return_to_shelf) and r_ == 'done':
            log('양쪽 접촉 확인 없이 그리퍼 닫힘 완료 → 파지 실패')
            return 'fail'
        _cnt[0] += 1
        if args.probe_pad and _cnt[0] % 12 == 1:
            _pi, _qi = world_pose(rb_item)
            _bar = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
            _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
            _cw = (_pr - _pl) / np.linalg.norm(_pr - _pl)
            log(f'    clamp t={_cnt[0]:3d} 관절 {np.rad2deg(motion._positions(motion.finger)[0]):5.1f}° 왼패드 {np.dot(_pl - _bar, _cw) * 1000:+6.1f} 오른패드 {np.dot(_pr - _bar, _cw) * 1000:+6.1f} mm(바중심 기준) '
                f'높이차 {(0.5 * (_pl[2] + _pr[2]) - _bar[2]) * 1000:+5.1f} mm 상자이동 {np.round((np.array(_pi) - p0_item) * 1000, 1).tolist()} 기울기 {item_state()[2]:.1f}° 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})} ({r_})')
        return r_

    if not run('td_clamp', clamp_fn, 10):
        finish('clamp_failed')
    step(60)
    if args.td_squeeze > 0:
        _tgt = np.array(motion.closed, float).copy()
        _cap = float(min(float(motion.close_threshold), 0.643))
        _ratio = (_cap + math.radians(args.td_squeeze) - float(motion.opened[0])) / max(1e-6, float(motion.closed[0] - motion.opened[0]))
        _cmd = np.array(motion.opened, float) + _ratio * (np.array(motion.closed, float) - np.array(motion.opened, float))
        motion.grip_hold = float(_cap + math.radians(args.td_squeeze))
        motion._finger_direct(_cmd)
        log(f'  조임 보강: 손가락 목표 {np.rad2deg(motion.grip_hold):.1f}° (상한 {np.rad2deg(_cap):.1f}° + {args.td_squeeze:.0f}°) · closed={np.round(np.rad2deg(np.array(motion.closed, float)), 1).tolist()}')
        step(60)
    gt_report('닫은 후')
    bbox_report('닫은 후')
    pl2, pr2 = pad_centers_tcp()
    mid_closed = 0.5 * (pl2 + pr2)
    gap_closed = float(np.linalg.norm(pr2 - pl2))
    p_t, q_t = world_pose(rcfg['tcp_prim'])
    mid_w = np.array(p_t) + _quat_to_rotm(q_t) @ mid_closed
    log(f'위에서 집기 클램프: 패드 간격 {gap_closed * 1000:.0f} mm · 닫힌 패드 중심 - 바 중심 = {np.round(mid_w - bar_ctr, 3).tolist()}')
    try:
        _pi, _qi = world_pose(rb_item)
        _bar_gt = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])          # 판정용 GT 바 중심 (상자 로컬 z 0.3425)
        _R_t = _quat_to_rotm(q_t)
        _pl_w = np.array(p_t) + _R_t @ pl2
        _pr_w = np.array(p_t) + _R_t @ pr2
        _cw = (_pr_w - _pl_w) / np.linalg.norm(_pr_w - _pl_w)
        log(f'  [GT] 손가락 관절 {np.round(np.rad2deg(motion._positions(motion.finger)), 1).tolist()}° (빈 손 닫힘 상한 ≈ 36.9°) · '
            f'바(GT)→왼패드 {np.dot(_bar_gt - _pl_w, _cw) * 1000:+.1f} mm · 오른패드→바 {np.dot(_pr_w - _bar_gt, _cw) * 1000:+.1f} mm · '
            f'바-패드중심 높이차 {(_bar_gt[2] - 0.5 * (_pl_w[2] + _pr_w[2])) * 1000:+.1f} mm · 바축방향 {np.dot(_bar_gt - 0.5 * (_pl_w + _pr_w), np.append(u_bar, 0.0)) * 1000:+.1f} mm')
    except Exception as exc:  # noqa: BLE001
        log(f'  [GT] 진단 실패: {exc}')
    result['topdown_clamp'] = {'pad_gap_m': gap_closed, 'mid_minus_bar_m': (mid_w - bar_ctr).tolist()}
    motion._gripping = True
    pos, q = td_tcp(bar_ctr + np.array([0, 0, args.td_up + args.lift]), psi0, mid_closed)
    _lc = [0]

    def lift_fn():
        r_ = motion.goto(pos, q)
        _lc[0] += 1
        if args.probe_pad and _lc[0] % 24 == 1:
            _pi, _qi = world_pose(rb_item)
            _bar = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
            _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
            _cw = (_pr - _pl) / np.linalg.norm(_pr - _pl)
            log(f'    lift t={_lc[0]:3d} 관절 {np.rad2deg(motion._positions(motion.finger)[0]):5.1f}° (목표 {np.rad2deg(motion.grip_hold) if getattr(motion, "grip_hold", None) is not None else float("nan"):5.1f}°) '
                f'왼패드 {np.dot(_pl - _bar, _cw) * 1000:+6.1f} 오른패드 {np.dot(_pr - _bar, _cw) * 1000:+6.1f} mm · 패드중심-바 높이 {(0.5 * (_pl[2] + _pr[2]) - _bar[2]) * 1000:+6.1f} mm · 상자 z {(np.array(_pi)[2] - p0_item[2]) * 1000:+6.1f} mm · 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
        return r_

    if not run('td_lift', lift_fn, 20):
        finish('lift_failed')
    if args.probe_pad:
        for _i in range(16):
            step(10)
            _pi, _qi = world_pose(rb_item)
            _tc, _ = world_pose(rcfg['tcp_prim'])
            log(f'    after-lift +{(_i + 1) * 10:3d}step 상자 z {(np.array(_pi)[2] - p0_item[2]) * 1000:+6.1f} mm 기울기 {item_state()[2]:5.1f}° 손가락 {np.rad2deg(motion._positions(motion.finger)[0]):5.1f}° '
                f'TCP z {_tc[2] - bar_ctr[2]:+.3f} 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
    step(120)
    p_l, _, tilt_l = item_state()
    rise = float(p_l[2] - p0_item[2])
    result['stages']['lift'] = {'rise_m': rise, 'tilt_deg': tilt_l}
    log(f'lift: 상승 {rise:.3f} m · 기울기 {tilt_l:.1f}°')
    if rise < 0.05:
        finish('hook_lift_failed')

    # 홈 · 운반 경로 (UR 베이스 둘레로 공전하며 손목도 같이 회전)
    if PHASE == 'unload':
        # 하역: 로봇 트레이 홈 → 책상 원위치. (로봇은 이미 책상 앞에 서 있음 · fwd/left 는 책상을 바라보는 방향)
        sp = np.array([desk_xy[0], desk_xy[1], float(args.desk_z)], float)
        slot_x = np.array([left[0], left[1], 0.0])                # 긴 변은 책상과 나란히 (로봇 좌우축)
        slot_y = np.array([fwd[0], fwd[1], 0.0])                  # 닫힘축 = 로봇 전방축
        args.no_slot_track = True
    else:
        sp, sq = world_pose(slots[slot_name])
        sp = np.array(sp, float)
        Rs = _quat_to_rotm(sq)
        slot_x, slot_y = Rs[:, 0], Rs[:, 1]
    chassis_c = np.array(world_pose(f'{rprim}/chassis_link')[0])
    z_slot = float(sp[2])
    z_bar_above_bottom = float(bar_ctr[2] - result['cv']['z_table'])
    P_slot = np.array([sp[0], sp[1], z_slot + z_bar_above_bottom + args.td_up])        # 닫힌 패드 중심 (상자 바닥 = 홈 바닥)
    if PHASE == 'regrasp':
        P_slot[:2] += np.asarray(slot_x[:2], float) / np.linalg.norm(slot_x[:2]) * float(REGRASP['shift_u'])   # 낮은 쪽을 쥔 채 놓으므로 패드 중심도 같은 만큼 이동
    if args.occupied and args.occupied != slot_name:
        away = sp[:2] - np.array(world_pose(slots[args.occupied])[0][:2])
        away /= np.linalg.norm(away)
        P_slot[:2] += away * args.occ_bias
        log(f'이웃 {args.occupied} 반대쪽으로 놓기 목표 {args.occ_bias * 1000:.0f} mm 치우침')
    P_lift = bar_ctr + np.array([0, 0, args.td_up + args.lift])
    z_carry = max(P_lift[2] + 0.03, P_slot[2] + (0.12 if PHASE == 'unload' else args.carry_z))
    if PHASE == 'regrasp':
        z_carry = P_lift[2] + 0.01                               # 살짝만 들었다 놓는다 (큰 운반 없음)
    if PHASE == 'unload':
        # 하역: 상자를 든 채 로봇 트레이 위를 공전하므로 상자 바닥이 트레이 테두리(홈 바닥 + 홈 깊이)보다 충분히 높아야 한다.
        # 목적지(책상)가 낮아도 이 높이는 보장한다 (적재 단계 운반 높이와 같은 여유 0.25 m).
        import robot_hardware as _rh0
        _rim = float(result['cv']['z_table']) + float(_rh0.TRAY_LAYOUTS['gripper'][slot_name][4])
        z_carry = max(z_carry, _rim + 0.25 + z_bar_above_bottom + args.td_up)
    ur = np.array(world_pose(f'{rprim}/ur_base_link')[0])
    v0, v1 = P_lift[:2] - ur[:2], P_slot[:2] - ur[:2]
    phi0, phi1 = math.atan2(v0[1], v0[0]), math.atan2(v1[1], v1[0])
    dphi = (phi1 - phi0 + math.pi) % (2 * math.pi) - math.pi
    r0, r1 = np.linalg.norm(v0), np.linalg.norm(v1)
    psi1 = math.atan2(slot_y[1], slot_y[0])                               # 닫힘축 = 홈 짧은 변 → 바 = 홈 긴 변
    need = psi1 - psi0 - dphi
    dyaw = (need + math.pi / 2) % math.pi - math.pi / 2                   # 패드는 좌우 대칭 → 180° 주기
    n = max(1, int(max(abs(math.degrees(dphi)), abs(math.degrees(dphi + dyaw))) // 6))
    # 운반 높이 프로필: 집은 직후(팔이 멀리 뻗은 상태)부터 최종 운반 높이로 바로 올리면 먼 상자는 팔 도달 한계를 넘는다.
    # 약간만 들어 올린 높이에서 출발해, 팔이 로봇 쪽으로 접혀 들어오는 공전 앞쪽 절반 동안 운반 높이까지 올린다.
    z_start = min(z_carry, P_lift[2] + 0.03)

    def z_profile(f_):
        return z_start + (z_carry - z_start) * min(1.0, f_ / 0.5)

    wps = [('td_carry_up', np.array([P_lift[0], P_lift[1], z_start]), psi0)]
    for k in range(1, n + 1):
        f = k / n
        ang = phi0 + dphi * f
        rr = r0 + (r1 - r0) * f
        wps.append((f'td_orbit{k}', np.array([ur[0] + rr * math.cos(ang), ur[1] + rr * math.sin(ang), z_profile(f)]), psi0 + (dphi + dyaw) * f))
    import robot_hardware as _rh
    slot_depth = float(_rh.TRAY_LAYOUTS['gripper'][slot_name][4])
    above_dz = (0.10 if PHASE == 'unload' else (0.06 if PHASE == 'regrasp' else slot_depth + 0.05))
    wps += [('slot_above', P_slot + np.array([0, 0, above_dz]), psi0 + dphi + dyaw),
            ('slot_down', P_slot + np.array([0, 0, 0.005]), psi0 + dphi + dyaw)]
    result['place_plan'] = {'dphi_deg': math.degrees(dphi), 'dyaw_deg': math.degrees(dyaw), 'z_carry': float(z_carry)}
    log(f'운반 경유점 {len(wps)}개 · 공전 {math.degrees(dphi):.0f}° · 손목 {math.degrees(dyaw):.0f}° · 운반고 {z_carry:.3f} · 홈 깊이 {slot_depth:.3f}')
    def _ik_chain(poses):
        """경유점 자세들을 앞 해를 시드로 이어서 풀어 연속적인 관절 경로를 만든다 (분기 점프 없음)."""
        base_ = world_pose(motion.base)
        motion.ik.set_robot_base_pose(*base_)
        qp = np.array(motion._positions(motion.arm), float)
        out = [qp.copy()]
        for pos_, quat_ in poses:
            quat_ = np.asarray(quat_, float) / np.linalg.norm(quat_)
            tq = q_mul(quat_, q_inv(motion.tcp_rotation))
            tp = np.asarray(pos_, float) - q_rot(tq, motion.tcp_offset)
            sol, ok = motion.ik.compute_inverse_kinematics('tool0', tp, tq, warm_start=qp,
                                                           position_tolerance=0.003, orientation_tolerance=0.03)
            if not ok or not motion._within_limits(motion.arm, sol):
                return None
            qp = np.asarray(sol, float)
            out.append(qp.copy())
        return out

    def _chain_ok(qs, dphi_total):
        """관절 경로가 연속적인지 검사: 점 사이 관절 변화가 크거나 J1 총 회전이 공전각과 크게 다르면 IK 해가 뒤집힌(팔이 등 뒤로 꺾인) 경로."""
        steps = [float(np.max(np.abs(qs[i + 1] - qs[i]))) for i in range(len(qs) - 1)]
        j1 = float(qs[-1][0] - qs[0][0])
        ok_ = max(steps) < 0.6 and abs(j1 - dphi_total) < 1.0
        if not ok_:
            log(f'  관절 경로 불연속: 점 간 최대 변화 {math.degrees(max(steps)):.0f}° · J1 총 {math.degrees(j1):+.0f}° (공전 {math.degrees(dphi_total):+.0f}°) → 국소 풀이로 재계산')
        return ok_

    def _ik_chain_local(poses, dphi_total):
        """이전 점의 관절을 시드로 J1 만 공전각만큼 진행시켜 로컬 풀이 → 팔 자세 분기가 바뀌지 않는 연속 경로."""
        motion.ik.set_robot_base_pose(*world_pose(motion.base))
        qp = np.array(motion._positions(motion.arm), float)
        out = [qp.copy()]
        per = dphi_total / max(1, len(poses))
        for pos_, quat_ in poses:
            quat_ = np.asarray(quat_, float) / np.linalg.norm(quat_)
            seed = qp.copy()
            seed[0] += per
            sol, res = motion._solve_local(seed, np.asarray(pos_, float), quat_, iters=60)
            if res[0] > 0.004 or res[1] > 0.04 or not motion._within_limits(motion.arm, sol):
                _lim = motion.limits[motion.arm]
                _bad = [j for j in range(6) if not (_lim[j, 0] <= sol[j] <= _lim[j, 1])]
                log(f'  국소 풀이 실패: 위치오차 {res[0] * 1000:.1f} mm 자세오차 {res[1]:.3f} · 관절(deg) {np.round(np.rad2deg(sol), 0).tolist()} · '
                    f'한계 초과 관절 {[(j + 1, round(math.degrees(float(sol[j])), 0), round(math.degrees(float(_lim[j, 0])), 0), round(math.degrees(float(_lim[j, 1])), 0)) for j in _bad]} · 점 {len(out)}/{len(poses)}')
                return None
            qp = np.asarray(sol, float)
            out.append(qp.copy())
        return out

    def _play_path(qs, vmax=None):
        """관절 경로를 min-jerk 시간배분으로 멈춤 없이 한 번에 재생."""
        vmax = float(args.carry_speed if vmax is None else vmax)
        qs = [np.asarray(q_, float) for q_ in qs]
        seg = [float(np.max(np.abs(qs[i + 1] - qs[i]))) for i in range(len(qs) - 1)]
        L = sum(seg)
        T = max(0.8, 1.875 * L / vmax)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        log(f'  관절 연속 회전: 경로 {len(qs)}점 · J1 {math.degrees(qs[-1][0] - qs[0][0]):+.0f}° · {T:.1f}s')
        t0 = sim_t[0]
        while sim_t[0] - t0 < T:
            u = (sim_t[0] - t0) / T
            d = L * (u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))
            i = min(max(int(np.searchsorted(cum, d, side='right')) - 1, 0), len(seg) - 1)
            f = 0.0 if seg[i] <= 1e-9 else (d - cum[i]) / seg[i]
            _qc = qs[i] + (qs[i + 1] - qs[i]) * min(max(f, 0.0), 1.0)
            motion._plan_to(_qc)
            step()
        t1 = sim_t[0]
        while sim_t[0] - t1 < 2.0 and float(np.max(np.abs(np.array(motion._positions(motion.arm)) - qs[-1]))) > math.radians(1.5):
            motion._plan_to(qs[-1])
            step()

    def _goto2(pos_, quat_):
        """motion.goto 가 IK 분기 때문에 실패하면, 현재 관절을 시드로 직접 풀어(연속 해) 같은 방식으로 명령한다."""
        r_ = motion.goto(pos_, quat_)
        if r_ != 'fail':
            return r_
        quat_ = np.asarray(quat_, float) / np.linalg.norm(quat_)
        tq = q_mul(quat_, q_inv(motion.tcp_rotation))
        tp = np.asarray(pos_, float) - q_rot(tq, motion.tcp_offset)
        motion.ik.set_robot_base_pose(*world_pose(motion.base))
        qn = np.array(motion._positions(motion.arm), float)
        sol, ok = motion.ik.compute_inverse_kinematics('tool0', tp, tq, warm_start=qn,
                                                       position_tolerance=0.003, orientation_tolerance=0.03)
        if not ok or not motion._within_limits(motion.arm, sol):
            return 'fail'
        motion._plan_to(np.asarray(sol, float))
        return 'running'

    _pre_chain = None
    _n_orb = sum(1 for w in wps if w[0].startswith('td_orbit'))
    if _n_orb:
        # 공전 경로 후보 탐색: 그리퍼가 좌우 대칭이라 손목 목표는 π 만큼 다르게 잡아도 같은 파지다. 공전도 반대 방향(2π 보완)이 가능하다.
        # IK 가 팔 자세 분기를 뒤집거나 J6 가 ±360° 한계를 넘는 조합을 피해 연속성 검사를 통과하는 첫 후보를 쓴다.
        def _orbit_poses(dphi_c, dyaw_c):
            out_ = []
            for k in range(1, _n_orb + 1):
                f_ = k / _n_orb
                ang_ = phi0 + dphi_c * f_
                rr_ = r0 + (r1 - r0) * f_
                P_ = np.array([ur[0] + rr_ * math.cos(ang_), ur[1] + rr_ * math.sin(ang_), z_profile(f_)])
                out_.append(td_tcp(P_, psi0 + (dphi_c + dyaw_c) * f_, mid_closed))
            return out_

        _dyaw_alt = dyaw - math.pi if dyaw > 0 else dyaw + math.pi
        _dphi_alt = dphi - 2 * math.pi if dphi > 0 else dphi + 2 * math.pi
        for _dp, _dy in ((dphi, dyaw), (dphi, _dyaw_alt), (_dphi_alt, dyaw), (_dphi_alt, _dyaw_alt)):
            _pc = _orbit_poses(_dp, _dy)
            _ch = _ik_chain(_pc)
            if _ch is None or not _chain_ok(_ch, _dp):
                _ch = _ik_chain_local(_pc, _dp)
                if _ch is not None and not _chain_ok(_ch, _dp):
                    _ch = None
            if _ch is not None:
                _pre_chain = (_ch, _dp, _dy)
                log(f'  공전 경로 선택: 공전 {math.degrees(_dp):+.0f}° · 손목 {math.degrees(_dy):+.0f}°')
                break
            log(f'  공전 후보 기각: 공전 {math.degrees(_dp):+.0f}° · 손목 {math.degrees(_dy):+.0f}°')
        if _pre_chain is not None:                       # 마지막 홈 위 자세도 선택된 손목 각에 맞춘다
            wps = [(n_, P_, (psi0 + _pre_chain[1] + _pre_chain[2]) if n_ in ('slot_above', 'slot_down') else psi_) for n_, P_, psi_ in wps]
    _orb = [w[0] for w in wps if w[0].startswith('td_orbit')]
    _orb_done = [False]
    _orb_ok = [False]
    for name, P, psi in wps:
        pos, q = td_tcp(P, psi, mid_closed)
        if _orb and name.startswith('td_orbit'):          # 공전 구간은 관절 경로를 한 번에 재생
            if not _orb_done[0]:
                _orb_done[0] = True
                _chain = _pre_chain[0] if _pre_chain is not None else None
                if _chain is not None:
                    _play_path(_chain)
                    p_c, _, t_c = item_state()
                    result['stages']['td_orbit'] = {'item': p_c.tolist(), 'tilt_deg': t_c}
                    if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
                        _tp_d = world_pose(rcfg['tcp_prim'])[0]
                        log(f'  [진단] 공전 중 낙하: 상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}° · TCP {np.round(_tp_d, 3).tolist()} · '
                            f'관절(deg) {np.round(np.rad2deg(motion._positions(motion.arm)), 0).tolist()} · 접촉 {({k: round(v, 1) for k, v in CF["f"].items()})}')
                        finish('dropped_during_td_orbit')
                    _orb_ok[0] = True
                else:
                    log('  관절 경로 IK 실패 → 경유점 방식으로 대체')
            if _orb_ok[0]:
                continue
        _wc = [0]
        _offc = [np.zeros(3)]

        def wp_fn(pos=pos, q=q, name=name):
            if name in ('slot_above', 'slot_down') and not args.no_slot_track:
                # 계획 때 잡은 홈 위치(sp) 이후 로봇 본체가 밀려 움직일 수 있음 (실측 A: 약 8 mm) → 홈 실시간 위치로 xy 보정
                if _wc[0] == 0:                                   # 단계 시작 때 한 번만 계산해 고정 (매 스텝 바꾸면 궤적이 계속 재계획돼 수렴 못 함)
                    _offc[0] = np.array(world_pose(slots[slot_name])[0], float) - sp
                    _offc[0][2] = 0.0
                    log(f'  {name}: 홈 실시간-계획 오프셋 {np.round(_offc[0][:2] * 1000, 1).tolist()} mm 보정')
                _inj = np.zeros(3)
                if PHASE == 'load' and args.inject_jam_mm and LOAD_IDX == 0:        # 시험 전용: 걸림 강제 발생
                    _inj[:2] = np.asarray(slot_y[:2], float) / np.linalg.norm(slot_y[:2]) * args.inject_jam_mm / 1000.0
                r_ = _goto2(pos + _offc[0] + _inj, q)
            else:
                r_ = _goto2(pos, q)
            _wc[0] += 1
            if args.trace_slot and name == 'slot_down' and _wc[0] == 1:
                _bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy])
                _ped = stage.GetPrimAtPath(slots[slot_name]).GetParent()
                log(f'    [geom] 홈 중심 {np.round(sp, 4).tolist()} · 홈 x축 {np.round(slot_x, 3).tolist()} y축 {np.round(slot_y, 3).tolist()}')
                for _c in Usd.PrimRange(_ped):
                    if _c.IsA(UsdGeom.Gprim) and (_c.GetName().startswith(('layer', 'chamfer_toolbox_A', 'block'))):
                        _r = _bc.ComputeWorldBound(_c).ComputeAlignedRange()
                        log(f'    [geom] {_c.GetName():24s} min {np.round(np.array(_r.GetMin()), 3).tolist()} max {np.round(np.array(_r.GetMax()), 3).tolist()}')
                _Ms = UsdGeom.Xformable(stage.GetPrimAtPath(slots[slot_name])).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
                for _c in Usd.PrimRange(_ped):
                    if _c.IsA(UsdGeom.Mesh) and _c.GetName().startswith(('layer0', 'layer1', 'layer2', 'chamfer_toolbox_A')):
                        _Mc = UsdGeom.Xformable(_c).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                        _pl = np.array([list(_Ms.Transform(_Mc.Transform(Gf.Vec3d(*map(float, q))))) for q in UsdGeom.Mesh(_c).GetPointsAttr().Get()])
                        log(f'    [geom-local] {_c.GetName():24s} 홈 로컬 x(긴변) {_pl[:, 0].min() * 1000:+7.1f}~{_pl[:, 0].max() * 1000:+7.1f}  y(짧은변) {_pl[:, 1].min() * 1000:+7.1f}~{_pl[:, 1].max() * 1000:+7.1f}  z {_pl[:, 2].min() * 1000:+6.1f}~{_pl[:, 2].max() * 1000:+6.1f} mm')
                for _c in Usd.PrimRange(stage.GetPrimAtPath(item_prim), Usd.TraverseInstanceProxies()):
                    if _c.HasAPI(UsdPhysics.CollisionAPI):
                        _Mc = UsdGeom.Xformable(_c).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                        _pts = UsdGeom.Mesh(_c).GetPointsAttr().Get() if _c.IsA(UsdGeom.Mesh) else None
                        _pl = np.array([list(_Ms.Transform(_Mc.Transform(Gf.Vec3d(*map(float, q))))) for q in _pts]) if _pts else np.zeros((1, 3))
                        _en = UsdPhysics.CollisionAPI(_c).GetCollisionEnabledAttr().Get()
                        _ap = _c.GetAttribute('physics:approximation').Get() if _c.HasAttribute('physics:approximation') else None
                        log(f'    [item-coll] {_c.GetPath()} type={_c.GetTypeName()} enabled={_en} approx={_ap} 홈 로컬 x {_pl[:, 0].min() * 1000:+7.1f}~{_pl[:, 0].max() * 1000:+7.1f} y {_pl[:, 1].min() * 1000:+7.1f}~{_pl[:, 1].max() * 1000:+7.1f} z {_pl[:, 2].min() * 1000:+7.1f}~{_pl[:, 2].max() * 1000:+7.1f}')
                _sw = lambda v: np.round(np.array(v) * 1000, 1).tolist()
                log(f'    [slot-pose] world_pose(slot) 월드 mm {_sw(world_pose(slots[slot_name])[0])} | USD slot xform 월드 mm {_sw(UsdGeom.Xformable(stage.GetPrimAtPath(slots[slot_name])).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())} | 훅이 쓴 sp {_sw(sp)}')
                _wp = np.array(world_pose(rb_item)[0], float)
                _slc = lambda v: np.round(np.array(_Ms.Transform(Gf.Vec3d(*map(float, v)))) * 1000, 1).tolist()
                log(f'    [item-pose] rb_item={rb_item} world_pose→홈로컬 {_slc(_wp)} | USD item xform {_slc(UsdGeom.Xformable(stage.GetPrimAtPath(item_prim)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())} | USD Shell xform {_slc(UsdGeom.Xformable(stage.GetPrimAtPath(item_prim + "/Shell")).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())} | item_state {_slc(item_state()[0])}')
                _r = _bc.ComputeWorldBound(stage.GetPrimAtPath(item_prim + '/Shell')).ComputeAlignedRange()
                log(f'    [geom] 상자 Shell min {np.round(np.array(_r.GetMin()), 3).tolist()} max {np.round(np.array(_r.GetMax()), 3).tolist()}')
            if args.trace_slot and name in ('slot_above', 'slot_down') and _wc[0] % 12 == 1:
                _pi, _qi = world_pose(rb_item)
                _d = np.array(_pi, float) - sp
                _tc = world_pose(rcfg['tcp_prim'])[0]
                _sl = np.array(world_pose(slots[slot_name])[0], float)
                log(f'    {name} t={_wc[0]:3d} 홈 실시간-계획 {np.round((_sl - sp) * 1000, 1).tolist()} mm · TCP z {_tc[2]:.3f} 상자-홈 긴변 {np.dot(_d, slot_x) * 1000:+6.1f} 짧은변 {np.dot(_d, slot_y) * 1000:+6.1f} 높이 {_d[2] * 1000:+6.1f} mm '
                    f'기울기 {item_state()[2]:5.1f}° 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
                if CF.get('pt'):
                    _Mi = np.linalg.inv(np.array(UsdGeom.Xformable(stage.GetPrimAtPath(slots[slot_name])).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T)
                    for _k, _pt in CF['pt'].items():
                        _lp = (_Mi @ np.append(_pt, 1.0))[:3] * 1000
                        log(f'      접촉점 {_k}: 홈 로컬 x(긴변) {_lp[0]:+7.1f} y(짧은변) {_lp[1]:+7.1f} z {_lp[2]:+7.1f} mm')
                    CF['pt'] = {}
            if args.probe_pad and name == 'td_carry_up' and _wc[0] % 24 == 1:
                _pi, _qi = world_pose(rb_item)
                _tc = world_pose(rcfg['tcp_prim'])[0]
                _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
                _bar = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
                log(f'    carry_up t={_wc[0]:3d} TCP z {_tc[2] - bar_ctr[2]:+.3f} 상자 z {(np.array(_pi)[2] - p0_item[2]) * 1000:+6.1f} mm 기울기 {item_state()[2]:5.1f}° '
                    f'패드중심-바 높이 {(0.5 * (_pl[2] + _pr[2]) - _bar[2]) * 1000:+5.1f} mm 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
            return r_

        if name == 'td_carry_up' or name.startswith('td_orbit'):      # 연속 운반: 경유점 근처면 서지 않고 다음 점으로
            _t0 = sim_t[0]
            ok_ = False
            while sim_t[0] - _t0 < 20 and sim_t[0] < args.timeout:
                _pt, _qt = world_pose(rcfg['tcp_prim'])
                _ang = 2 * math.acos(min(1.0, abs(float(np.dot(_qt, q / np.linalg.norm(q))))))
                if np.linalg.norm(np.array(_pt) - pos) < args.carry_blend_m and _ang < math.radians(8):
                    ok_ = True
                    break
                if wp_fn() == 'fail':
                    break
                step()
            if ok_:
                p_c, _, t_c = item_state()
                if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
                    finish(f'dropped_during_{name}')
                continue
        ok_ = run(name, wp_fn, 20 if name != 'slot_down' else 3)
        if not ok_ and name == 'slot_down' and args.reseat_tries > 0:
            # 걸림 예외 처리: 틀에 걸린 채 계속 누르면 기울기만 커진다. 수직으로 살짝 들어 올려 걸림을 풀고 다시 내려놓는다.
            for att in range(1, args.reseat_tries + 1):
                p_now, _ = world_pose(rcfg['tcp_prim'])
                p_b, _, t_b = item_state()
                log(f'  걸림 감지 → 재안착 {att}/{args.reseat_tries}: 상자 z {p_b[2]:.3f} 기울기 {t_b:.1f}° · 수직 {args.reseat_lift * 1000:.0f} mm 상승')
                up_pos = np.array(p_now, float) + np.array([0.0, 0.0, args.reseat_lift])
                run(f'reseat{att}_lift', lambda up_pos=up_pos, q=q: motion.goto(up_pos, q), 5)
                step(24)
                _lo2 = np.array(world_pose(slots[slot_name])[0], float) - sp
                _lo2[2] = 0.0
                if args.no_slot_track:
                    _lo2[:] = 0.0
                if run(f'reseat{att}_down', lambda pos=pos, q=q, _lo2=_lo2: motion.goto(pos + _lo2, q), 3):
                    ok_ = True
                    result['reseat'] = {'tries': att}
                    log(f'  재안착 {att}회째 성공')
                    break
        if not ok_ and name == 'slot_down' and args.search_mm > 0:
            d = args.search_mm / 1000.0
            tries = [(+d, 0), (-d, 0), (0, +d), (0, -d), (+2 * d, 0), (-2 * d, 0), (0, +2 * d), (0, -2 * d)]
            for kk, (da, db) in enumerate(tries, 1):
                off = np.append(slot_y[:2] * da + slot_x[:2] * db, 0.0)
                _lo = np.array(world_pose(slots[slot_name])[0], float) - sp
                _lo[2] = 0.0
                if args.no_slot_track:
                    _lo[:] = 0.0
                run(f'search{kk}_up', lambda pos=pos, q=q, off=off, _lo=_lo: motion.goto(pos + _lo + off + np.array([0, 0, 0.03]), q), 5)
                ok_ = run(f'search{kk}_down', lambda pos=pos, q=q, off=off, _lo=_lo: motion.goto(pos + _lo + off, q), 5)
                if ok_:
                    log(f'  넣기 탐색 {kk}회째 성공 (홈 짧은변 {da * 1000:+.0f} mm · 긴변 {db * 1000:+.0f} mm)')
                    result['insert_search'] = {'tries': kk, 'a_mm': da * 1000, 'b_mm': db * 1000}
                    break
            else:
                result['insert_search'] = {'tries': len(tries), 'ok': False}
        if not ok_ and name == 'slot_down':
            p_f, q_f, t_f = item_state()
            d = p_f - sp
            log(f'  slot_down 막힘: 상자-홈 차이 긴변 {np.dot(d, slot_x):+.3f} 짧은변 {np.dot(d, slot_y):+.3f} 높이 {d[2]:+.3f} 기울기 {t_f:.1f}°')
            result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f, 'blocked': True}
            break
        if not ok_:
            p_f, _, t_f = item_state()
            result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f}
            _tp, _tq = world_pose(rcfg['tcp_prim'])
            log(f'  [진단] {name} 실패: 목표 TCP {np.round(pos, 3).tolist()} · 실제 TCP {np.round(_tp, 3).tolist()} · '
                f'오차 {np.linalg.norm(np.asarray(_tp) - pos):.3f} m · 도달가능 {motion.can_reach(pos, q)} · '
                f'관절(deg) {np.round(np.rad2deg(motion._positions(motion.arm)), 0).tolist()}')
            finish(f'{name}_failed')
        step(24 if name != 'slot_above' else 60)
        p_c, q_c, t_c = item_state()
        xb = _quat_to_rotm(q_c)[:2, 0]
        yaw_s = (math.degrees(math.atan2(xb[0] * slot_x[1] - xb[1] * slot_x[0], float(np.dot(xb, slot_x[:2])))) + 90) % 180 - 90
        result['stages'][name] = {'item': p_c.tolist(), 'tilt_deg': t_c, 'yaw_vs_slot_deg': yaw_s}
        log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}° · 홈 대비 yaw {yaw_s:+.1f}°')
        if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
            finish(f'dropped_during_{name}')
    step(120)
    run('td_release', lambda: motion.gripper(False), 10)
    step(60)
    motion._gripping = False
    p_rel, q_rel = world_pose(rcfg['tcp_prim'])
    p_rel = np.array(p_rel, float)
    q_rel = np.array(q_rel, float)
    released_ok = run('td_retreat_up', lambda: motion.goto(p_rel + np.array([0, 0, 0.25]), q_rel), 15)
    p_c, _, t_c = item_state()
    result['stages']['td_retreat_up'] = {'item': p_c.tolist(), 'tilt_deg': t_c}
    log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}°')
    step(240)
    judge(released_ok)

# ── 3) 걸기 자세: 접근 = 바에 수직 (로봇 쪽 → 상자), 닫힘축 = 수직 ─────────
ur_xy = np.array(world_pose(f'{rprim}/ur_base_link')[0][:2])
a_h = np.array([-u_bar[1], u_bar[0]])
if np.dot(a_h, c_bar - ur_xy) < 0:
    a_h = -a_h
tilt = math.radians(args.tilt_deg)
a_w = np.array([a_h[0] * math.cos(tilt), a_h[1] * math.cos(tilt), math.sin(tilt)])   # 손끝 위로
app_l, close_l, pad_l, pad_r = tcp_frame_vectors()
width_l = np.cross(app_l, close_l)
B_t = np.column_stack([app_l, close_l, width_l])


def hook_quat(aw, close_down):
    c_w = np.array([0.0, 0.0, -1.0 if close_down else 1.0])
    c_w -= np.dot(c_w, aw) * aw
    c_w /= np.linalg.norm(c_w)
    B_w = np.column_stack([aw, c_w, np.cross(aw, c_w)])
    return _rotm_to_quat(B_w @ B_t.T)


def hook_tcp(aw, q, along, dz=0.0):
    """아래 손가락 패드 중심이 (바 중심 + along*수평접근, z_hook + dz) 에 오도록 TCP 위치."""
    R = _quat_to_rotm(q)
    lo = pad_l if (R @ pad_l)[2] < (R @ pad_r)[2] else pad_r
    target = np.array([c_bar[0], c_bar[1], z_hook + dz]) + along * np.append(a_h, 0.0)
    return target - R @ lo


in_d = bar_wid / 2 + args.insert
plan_q = None
for close_down in (True, False):
    q = hook_quat(a_w, close_down)
    pts_chk = [hook_tcp(a_w, q, -0.15, 0.0), hook_tcp(a_w, q, in_d), hook_tcp(a_w, q, in_d, args.lift)]
    if all(motion.can_reach(p, q) for p in pts_chk):
        plan_q = q
        break
if plan_q is None:
    plan_q = hook_quat(a_w, True)
    log('WARN 걸기 자세 IK 사전확인 실패 · 그대로 시도')
result['hook_plan'] = {'approach_xy': a_h.tolist(), 'insert_m': in_d, 'tilt_deg': args.tilt_deg}

seq = [
    ('pre_high', lambda: motion.goto(hook_tcp(a_w, plan_q, -0.18, 0.10), plan_q), 25),
    ('pre', lambda: motion.goto(hook_tcp(a_w, plan_q, -0.12, 0.0), plan_q), 15),
    ('insert', lambda: motion.goto(hook_tcp(a_w, plan_q, in_d, 0.0), plan_q), 15),
]
for name, fn, to in seq:
    if not run(name, fn, to):
        finish(f'{name}_failed')
step(60)
lift_comp = 0.0
if args.clamp:
    if not run('clamp', lambda: motion.gripper(True), 10):
        finish('clamp_failed')
    lift_comp = max(0.0, (result['cv']['z_bar_top'] - args.bar_thick) - result['cv']['z_hook'])
    step(60)
    _, _, pl2, pr2 = tcp_frame_vectors()                  # 닫힌 손가락 패드 (TCP 프레임 · 로봇 자기 기구학)
    lo_old = pad_l if (_quat_to_rotm(plan_q) @ pad_l)[2] < (_quat_to_rotm(plan_q) @ pad_r)[2] else pad_r
    lo_new = pl2 if lo_old is pad_l else pr2
    d_app = float(np.dot(lo_new - lo_old, app_l))
    d_cls = float(np.linalg.norm(lo_new - lo_old - d_app * app_l))
    if args.probe_pad:
        bar_c = np.array([*result['cv']['bar_center_xy'], result['cv']['z_bar_top'] - 0.5 * args.bar_thick])
        for side_ in ('left', 'right'):
            gg = pad_geometry(side_)
            cc, ui, ut, uw = pad_world(gg) if False else (None, None, None, None)
            pp_, pq_ = world_pose(str(gg['pad'].GetPath()))
            Rp_ = _quat_to_rotm(pq_)
            cc = np.array(pp_) + Rp_ @ gg['c_loc']
            ui, ut, uw = Rp_ @ gg['u_in'], Rp_ @ gg['u_tip'], Rp_ @ gg['u_w']
            d = bar_c - cc
            log(f'PROBE {side_}: 패드 L(in,tip,w)=({gg["L_in"]:.3f},{gg["L_tip"]:.3f},{gg["L_w"]:.3f}) · 바(GT 높이) 패드좌표 in={np.dot(d, ui):+.3f} '
                f'tip={np.dot(d, ut):+.3f} w={np.dot(d, uw):+.3f} · 패드 윗면 z={cc[2]:.3f} 바 중심 z={bar_c[2]:.3f}')
    if args.probe_pad:
        bc_ = np.array([*result['cv']['bar_center_xy'], result['cv']['z_bar_top'] - 0.5 * args.bar_thick])
        ub_ = np.array([*u_bar, 0.0])
        snap('clamp_end', bc_ + ub_ * 0.55 + np.array([0, 0, 0.08]), bc_)
        snap('clamp_side', bc_ - np.append(a_h, 0.0) * 0.55 + np.array([0, 0, 0.12]), bc_)
        pi_, _ = world_pose(str(stage.GetPrimAtPath(f'{rprim}/gripper_left_inner_finger_pad').GetPath()))
        it_ = world_pose(rb_item)[0]
        log(f'PROBE 상자 원점 이동(초기 대비) {np.round(np.array(it_) - p0_item, 3).tolist()}')
    log(f'클램프 패드 이동: 접근축 {d_app:+.3f} m · 닫힘축 {d_cls:.3f} m')
    result['clamp_pad_shift'] = {'approach_m': d_app, 'closing_m': d_cls}
    pad_l, pad_r = pl2, pr2
    lift_comp = 0.0                                       # 닫힌 패드 기준으로 높이 재계산 (아래)
    log(f'클램프: 아래 손가락이 바 밑면까지 올라가며 상자 예상 상승 {lift_comp:.3f} m')
motion._gripping = True                                  # 운반 속도(느림) 사용 · 손가락은 열린 그대로
if not run('lift', lambda: motion.goto(hook_tcp(a_w, plan_q, in_d, args.lift), plan_q), 20):
    finish('lift_failed')
step(120)
p_l, _, tilt_l = item_state()
rise = float(p_l[2] - p0_item[2])
result['stages']['lift'] = {'rise_m': rise, 'tilt_deg': tilt_l}
log(f'lift: 상승 {rise:.3f} m · 기울기 {tilt_l:.1f}°')
if rise < 0.05:
    finish('hook_lift_failed')

# ── 4) 운반 → 홈 위 ──────────────────────────────────────────────────────
sp, sq = world_pose(slots[slot_name])
sp = np.array(sp, float)
Rs = _quat_to_rotm(sq)
slot_x = Rs[:, 0]                                        # 홈 긴 변 (차체 앞뒤)
slot_y = Rs[:, 1]
# 손가락(수평 접근)은 홈 긴 변에 수직 · 차체 바깥쪽에서 안쪽으로 (옆 홈 상자 손잡이를 피함)
chassis_c = np.array(world_pose(f'{rprim}/chassis_link')[0])
a2 = slot_y[:2] / np.linalg.norm(slot_y[:2])
if np.dot(a2, sp[:2] - chassis_c[:2]) < 0:
    a2 = -a2                                             # 바깥(=홈에서 먼 쪽)→ 안 방향이 되도록 a2 는 '들어가는' 방향
# 홈 중심이 차체 중심보다 바깥쪽이면 바깥에서 안으로 들어와야 하므로 접근 방향 = 안쪽
a2 = -a2
def _place_ok(a_dir):
    P = np.array([sp[0], sp[1], sp[2] + 0.30]) + np.append(a_dir * 0.05, 0)
    chk = [P + np.array([0, 0, 0.25]), P, P - np.append(a_dir * 0.20, 0), P - np.append(a_dir * 0.20, 0) + np.array([0, 0, 0.20])]
    q = hook_quat(np.array([a_dir[0], a_dir[1], 0.0]), True)
    R = _quat_to_rotm(q)
    lo = pad_l if (R @ pad_l)[2] < (R @ pad_r)[2] else pad_r
    return all(motion.can_reach(c - R @ lo, q) for c in chk)


if args.occupied and args.occupied != slot_name:
    occ_c = np.array(world_pose(slots[args.occupied])[0][:2])
    want = np.sign(np.dot(occ_c - sp[:2], a2)) or 1.0      # 손끝이 이웃 쪽 · 몸통/후퇴는 반대편
    if want < 0:
        a2 = -a2
    log(f'홈 접근: 이웃 {args.occupied} 반대편에서 진입 (도달 {"OK" if _place_ok(a2) else "NG"})')
elif not _place_ok(a2) and _place_ok(-a2):
    log('홈 접근: 바깥→안 방향 도달 불가 → 반대 방향 사용')
    a2 = -a2
if args.flip_place:
    a2 = -a2
    log('진단: 홈 접근 방향 반전')
result['place_approach_xy'] = a2.tolist()
a2_w = np.array([a2[0] * math.cos(tilt), a2[1] * math.cos(tilt), math.sin(tilt)])
# 상자 기준 손가락 위치(걸린 상태) 유지: 바 중심 = 홈 중심, 상자 바닥 = 홈 바닥
hook_above_bottom = z_hook - z_table                     # 걸 높이 - 상자 바닥 (CV)
c_bar = sp[:2]                                           # hook_tcp 재사용 (바 중심 → 홈 중심)
a_h = a2
q2 = None
for close_down in (True, False):
    q = hook_quat(a2_w, close_down)
    if all(motion.can_reach(hook_tcp(a2_w, q, in_d, d), q) for d in (args.carry_z, 0.02)):
        q2 = q
        break
if q2 is None:
    q2 = hook_quat(a2_w, True)
    log('WARN 홈 자세 IK 사전확인 실패 · 그대로 시도')
z_slot = float(sp[2])
z_hook = z_slot + hook_above_bottom                      # 상자 바닥이 홈 바닥일 때 아래 패드 높이





def motion_last_up():
    p_tcp, _ = world_pose(rcfg['tcp_prim'])
    return np.array(p_tcp) + np.array([0, 0, 0.12])


def ik_joints(pos, quat):
    """can_reach 와 같은 시드 탐색으로 관절해를 구하고, 현재 관절에 가장 가까운 해를 고른다."""
    import arm_motion as am
    quat = np.asarray(quat, float) / np.linalg.norm(quat)
    base = world_pose(motion.base)
    tool_quat = q_mul(quat, q_inv(motion.tcp_rotation))
    tool_pos = np.asarray(pos, float) - q_rot(tool_quat, motion.tcp_offset)
    motion.ik.set_robot_base_pose(*base)
    q_now = motion._positions(motion.arm)
    best = None
    for seed0 in (q_now, am._SIDE_REAR_SEED, am._SIDE_FRONT_SEED, am._REAR_TRAY_SEED):
        for w3 in (0.0, -90.0, 90.0, 180.0):
            sd = np.array(seed0, float).copy()
            if w3:
                sd[5] = np.deg2rad(w3)
            sol, ok = motion.ik.compute_inverse_kinematics('tool0', tool_pos, tool_quat, warm_start=sd,
                                                           position_tolerance=0.003, orientation_tolerance=0.03)
            if ok and motion._within_limits(motion.arm, sol):
                d = float(np.max(np.abs(np.asarray(sol) - q_now)))
                if best is None or d < best[0]:
                    best = (d, np.asarray(sol, float))
    return None if best is None else best[1]


def pose_at(P, ah, close_down=True):
    """아래 패드 중심 = P, 수평 접근 = ah 인 TCP (pos, quat)."""
    ah = np.asarray(ah, float)[:2] / np.linalg.norm(ah[:2])
    aw = np.array([ah[0] * math.cos(tilt), ah[1] * math.cos(tilt), math.sin(tilt)])
    q = hook_quat(aw, close_down)
    R = _quat_to_rotm(q)
    lo = pad_l if (R @ pad_l)[2] < (R @ pad_r)[2] else pad_r
    return np.asarray(P, float) - R @ lo, q


def rotz(v, ang):
    c, s_ = math.cos(ang), math.sin(ang)
    return np.array([c * v[0] - s_ * v[1], s_ * v[0] + c * v[1]])


ah0 = np.array(result['hook_plan']['approach_xy'])
P_lift = np.array([*result['cv']['bar_center_xy'], result['cv']['z_hook'] + args.lift]) + np.append(ah0 * in_d, 0)
z_slot = float(sp[2])
hook_above_bottom = result['cv']['z_hook'] - result['cv']['z_table']
if args.clamp:   # 닫힌 아래 패드 중심 ≈ 바 밑면 - 패드 반두께(0.008)
    hook_above_bottom = (result['cv']['z_bar_top'] - args.bar_thick - 0.008) - result['cv']['z_table']
P_slot = np.array([sp[0], sp[1], z_slot + hook_above_bottom]) + np.append(a2 * in_d, 0)
if args.occupied and args.occupied != slot_name:
    away = sp[:2] - np.array(world_pose(slots[args.occupied])[0][:2])
    away /= np.linalg.norm(away)
    P_slot[:2] += away * args.occ_bias
    log(f'이웃 {args.occupied} 반대쪽으로 놓기 목표 {args.occ_bias * 1000:.0f} mm 치우침')
z_carry = max(P_lift[2] + 0.10, P_slot[2] + args.carry_z)
ur = np.array(world_pose(f'{rprim}/ur_base_link')[0])
v0, v1 = P_lift[:2] - ur[:2], P_slot[:2] - ur[:2]
phi0, phi1 = math.atan2(v0[1], v0[0]), math.atan2(v1[1], v1[0])
dphi = (phi1 - phi0 + math.pi) % (2 * math.pi) - math.pi
r0, r1 = np.linalg.norm(v0), np.linalg.norm(v1)
wps = [('carry_up', np.array([P_lift[0], P_lift[1], z_carry]), ah0)]
ah_end = rotz(ah0, dphi)
dyaw = math.atan2(ah_end[0] * a2[1] - ah_end[1] * a2[0], float(np.dot(ah_end, a2)))
n = max(1, int(max(abs(math.degrees(dphi)), abs(math.degrees(dphi + dyaw))) // 10))
for k in range(1, n + 1):          # 공전과 손목 yaw 를 동시에 보간 (홈이 베이스에 가까워도 TCP 가 베이스에 붙지 않게)
    f = k / n
    ang = phi0 + dphi * f
    rr = r0 + (r1 - r0) * f
    wps.append((f'orbit{k}', np.array([ur[0] + rr * math.cos(ang), ur[1] + rr * math.sin(ang), z_carry]),
                rotz(ah0, (dphi + dyaw) * f)))
import robot_hardware as _rh
slot_depth = float(_rh.TRAY_LAYOUTS['gripper'][slot_name][4])          # 홈 깊이 (#52 설정 · 0.13 m)
above_dz = slot_depth + 0.05                                            # 블록 윗면 + 5 cm 에서 정렬 후 수직 하강
log(f'홈 깊이 {slot_depth:.3f} m → 정렬 높이 = 홈 바닥 + {above_dz:.3f} m')
wps += [('slot_above', P_slot + np.array([0, 0, above_dz]), a2), ('slot_down', P_slot + np.array([0, 0, 0.005 - lift_comp]), a2)]
log(f'홈 중심 {np.round(sp, 3).tolist()} · 홈 x축 {np.round(slot_x, 3).tolist()} · 걸기점 목표 {np.round(P_slot, 3).tolist()}')
log(f'운반 경유점 {len(wps)}개 · 공전 {math.degrees(dphi):.0f}° · 손목 {math.degrees(dyaw):.0f}° · 운반고 {z_carry:.3f}')
for name, P, ah in wps:
    pos, q = pose_at(P, ah)
    ok_ = run(name, lambda pos=pos, q=q: motion.goto(pos, q), 20 if name != 'slot_down' else 5)
    if not ok_ and name == 'slot_down' and args.search_mm > 0:
        # 막힘 = 목표 높이 미도달 (로봇 자신의 신호). 3 cm 올려 손가락축(a2)·바축 방향으로 옮겨 재시도
        d = args.search_mm / 1000.0
        ax_b = np.array([-a2[1], a2[0]])
        tries = [(+d, 0), (-d, 0), (0, +d), (0, -d), (+2 * d, 0), (-2 * d, 0), (0, +2 * d), (0, -2 * d)]
        for k, (da, db) in enumerate(tries, 1):
            off = np.append(a2 * da + ax_b * db, 0.0)
            run(f'search{k}_up', lambda pos=pos, q=q, off=off: motion.goto(pos + off + np.array([0, 0, 0.03]), q), 5)
            ok_ = run(f'search{k}_down', lambda pos=pos, q=q, off=off: motion.goto(pos + off, q), 5)
            if ok_:
                log(f'  넣기 탐색 {k}회째 성공 (손가락축 {da * 1000:+.0f} mm · 바축 {db * 1000:+.0f} mm)')
                result['insert_search'] = {'tries': k, 'a_mm': da * 1000, 'b_mm': db * 1000}
                break
        else:
            result['insert_search'] = {'tries': len(tries), 'ok': False}
    if not ok_ and name == 'slot_down':
        p_f, q_f, t_f = item_state()
        d = p_f - sp
        xb = _quat_to_rotm(q_f)[:2, 0]
        yb = (math.degrees(math.atan2(xb[0] * slot_x[1] - xb[1] * slot_x[0], float(np.dot(xb, slot_x[:2])))) + 90) % 180 - 90
        log(f'  slot_down 막힘 시 홈 대비 yaw {yb:+.1f}°')
        log(f'  slot_down 막힘: 상자-홈 차이 앞뒤 {np.dot(d, slot_x):+.3f} 좌우 {np.dot(d, slot_y):+.3f} 높이 {d[2]:+.3f} 기울기 {t_f:.1f}°')
        result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f, 'blocked': True}
        snap('blocked_top', sp + np.array([0.02, 0.0, 1.3]), sp + np.array([0, 0, 0.2]))
        snap('blocked_rear', sp + np.append(-slot_x[:2] * 1.2, 0.55), sp + np.array([0, 0, 0.2]))
        snap('blocked_side', sp + np.append(-a2 * 1.2, 0.45), sp + np.array([0, 0, 0.2]))
        break
    if not ok_:
        p_f, _, t_f = item_state()
        result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f}
        finish(f'{name}_failed')
    step(24 if name != 'slot_above' else 240)                # 홈 위에서 1 s 정지 → 흔들림 감쇠 후 하강
    p_c, q_c, t_c = item_state()
    xb = _quat_to_rotm(q_c)[:2, 0]
    yaw_s = math.degrees(math.atan2(xb[0] * slot_x[1] - xb[1] * slot_x[0], float(np.dot(xb, slot_x[:2]))))
    yaw_s = (yaw_s + 90) % 180 - 90                                  # 상자 앞뒤 대칭
    result['stages'][name] = {'item': p_c.tolist(), 'tilt_deg': t_c, 'yaw_vs_slot_deg': yaw_s}
    log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}° · 홈 대비 yaw {yaw_s:+.1f}°')
    if p_c[2] < P[2] - hook_above_bottom - 0.25:
        finish(f'dropped_during_{name}')
c_bar = sp[:2]
z_hook = P_slot[2]
a_h = a2
q2 = pose_at(P_slot, a2)[1]
a2_w = np.array([a2[0] * math.cos(tilt), a2[1] * math.cos(tilt), math.sin(tilt)])
step(120)
if args.clamp:
    run('unclamp', lambda: motion.gripper(False), 10)
    step(60)
z_hook = P_slot[2] - lift_comp
motion._gripping = False
p_rel, q_rel = world_pose(rcfg['tcp_prim'])
p_rel = np.array(p_rel, float)
q_rel = np.array(q_rel, float)
back = np.append(a2, 0.0)
released_ok = True
# 손끝 갈고리가 바 밑을 지나도록 내림 · 몸통 윗면에 닿으면(도달 못 함) 그 자리를 바닥으로 보고 5 mm 띄움
reached = run('unhook_down', lambda: motion.goto(p_rel + np.array([0, 0, -args.unhook_drop]), q_rel), 3)
p_now = np.array(world_pose(rcfg['tcp_prim'])[0], float)
if not reached:
    log(f'  unhook_down 접촉 정지: {p_rel[2] - p_now[2]:.3f} m 내려감 → 5 mm 띄워 후퇴')
p_low = p_now + np.array([0, 0, 0.005]) if not reached else p_now
result['unhook_drop_m'] = float(p_rel[2] - p_now[2])
for name, tgt, to in [
    ('unhook_settle', p_low, 5),
    ('retreat', p_low - 0.20 * back, 15),
    ('retreat_up', p_low - 0.20 * back + np.array([0, 0, 0.20]), 15),
]:
    if not run(name, lambda tgt=tgt: motion.goto(tgt, q_rel), to):
        result['stages'][name] = 'failed'
        released_ok = False
        break
    p_c, _, t_c = item_state()
    result['stages'][name] = {'item': p_c.tolist(), 'tilt_deg': t_c}
    log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}°')
step(240)

judge(released_ok)
