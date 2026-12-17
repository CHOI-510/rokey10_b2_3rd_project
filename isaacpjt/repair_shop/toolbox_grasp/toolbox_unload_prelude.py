# 하역 단계 prelude (--return-to-shelf · PHASE == 'unload').
# 앞 단계(load)에서 상자는 로봇 트레이 홈에 들어가 있다. 로봇을 책상 앞으로 옮기고(시험에서는 순간이동 = 실제 Nav2 주행),
# 홈에 놓인 상자(관제가 아는 홈 pose · 상자 규격)를 기존 상공 몸통 파지로 집어 책상 원위치에 내려놓는다.
# toolbox_body_grasp_test.py 가 이 파일 + toolbox_grasp_sequence.py 의 '5) 판정' 이하를 합쳐 exec 한다.
yaw_d = float(args.desk_yaw)
fwd_d = np.array([math.cos(yaw_d), math.sin(yaw_d)])
left_d = np.array([-fwd_d[1], fwd_d[0]])
base_d = DESK_XY[args.item] - fwd_d * args.desk_standoff
desk_xy = DESK_XY[args.item]
_slot_live = np.array(world_pose(slots[slot_name])[0], float)
_box_live = item_state()[0]
log(f'하역 시작: 상자가 홈에 있음 (홈-상자 거리 {np.linalg.norm(_box_live[:2] - _slot_live[:2]) * 1000:.0f} mm) · 로봇 → 책상 앞 {np.round(base_d, 2).tolist()}')
motion.gripper(False)
step(max(4, int(round(0.20 / PHYS_DT))))
if UNLOAD_IDX == 0:
    # 트레이 앞 → 책상 앞 운송(장거리)은 Nav2 몫이라 시험에서는 순간이동으로 대체. 홈에 실린 모든 상자를 같은 강체 변환으로 함께 이동
    teleport_base(base_d, yaw_d, carry_rbs=[resolve_rigid_body_path(ITEM_PRIMS[n_]) for n_ in LOADED_REMAINING])
else:
    # 같은 책상 앞에서 다음 상자 위치로 가는 짧은 이동은 순간이동 없이 메카넘 4륜 속도 구동으로 간다
    if not drive_base(base_d, yaw_d):
        finish('desk_drive_failed')
fwd, left, yaw_r, base_xy = fwd_d, left_d, yaw_d, base_d
step(max(8, int(round(0.45 / PHYS_DT))))
_slot_live = np.array(world_pose(slots[slot_name])[0], float)
p_c, q_c, t_c = item_state()
log(f'  [순간이동] 이동 후 홈-상자 거리 {np.linalg.norm(p_c[:2] - _slot_live[:2]) * 1000:.0f} mm · 상자 기울기 {t_c:.1f}°')
if np.linalg.norm(p_c[:2] - _slot_live[:2]) > 0.05 or t_c > 5.0:
    finish('box_moved_in_tray_during_transport')
# 팔 위치 정렬: 앞 품목을 책상에 놓은 직후처럼 팔이 책상 위(홈 반대편)에 있으면 곧바로 홈을 잡으러 갈 수 없다(IK 가 뒤집힘).
# 적재 때 홈 위에서 접은 홈 자세(scan_home)로 돌아간 경로의 역순으로, 접은 자세를 거쳐 홈 위 준비 자세로 복귀한다.
_qr = SLOT_READY_Q.get(args.item)
if _qr is not None:
    _q_now = np.array(motion._positions(motion.arm), float)
    _dj1 = abs((_q_now[0] - _qr[0] + math.pi) % (2 * math.pi) - math.pi)
    if _dj1 > math.radians(60):
        log(f'  팔이 홈 위가 아님 (J1 차이 {math.degrees(_dj1):.0f}°) → 접은 자세 거쳐 홈 위 준비 자세로 복귀')
        if not run('to_fold', lambda: motion.goto_joints(np.deg2rad([0, -95, 130, 55, 90, 0])), 25):
            finish('to_fold_failed')
        if not run('to_slot_ready', lambda: motion.goto_joints(_qr), 25):
            finish('to_slot_ready_failed')
# 손목 관절 감김 풀기: 적재 단계의 회전이 누적돼 J6 가 -357° 까지 감겨 있으면 하역 회전이 관절 한계(±360°)에 걸린다.
# 그리퍼는 열려 있고 좌우 대칭이라 등가 각도(2π 배수)로 되돌려도 자세는 같다.
_qn = np.array(motion._positions(motion.arm), float)
_qw = _qn.copy()
for _j in (3, 4, 5):
    if abs(_qn[_j]) > 1.5 * math.pi:                        # 한계(±360°)에 가까워진 경우(±270° 초과)만 2π 배수로 되감는다. ±200° 는 여유가 충분하므로 돌리지 않는다
        _qw[_j] = _qn[_j] - 2 * math.pi * round(_qn[_j] / (2 * math.pi))
if float(np.max(np.abs(_qw - _qn))) > 0.1:
    log(f'  손목 감김 풀기: 관절(deg) {np.round(np.rad2deg(_qn), 0).tolist()} → {np.round(np.rad2deg(_qw), 0).tolist()}')
    if not run('unwrap_wrist', lambda: motion.goto_joints(_qw), 25):
        finish('unwrap_wrist_failed')
_bp_after = np.array(world_pose(f'{rprim}/base_link')[0][:2])
if np.linalg.norm(_bp_after - base_d) > 0.05:
    log(f'  [경고] 이동 후 차체 위치 {np.round(_bp_after, 3).tolist()} (목표 {np.round(base_d, 3).tolist()}) · 책상과 간섭 가능')
    finish('base_displaced_after_teleport')
args.elbow_up = False                                        # 팔이 홈 위에서 시작 → 직접 접근 (옆으로 접히는 해 방지)
table_z_guess = float(args.desk_z)
_sp0, _sq0 = world_pose(slots[slot_name])
_sp0 = np.array(_sp0, float)
_slot_long = _quat_to_rotm(_sq0)[:2, 0]
u_bar = _slot_long / np.linalg.norm(_slot_long)
c_bar = _sp0[:2].copy()
_size = (item_cfg.get('fallback_size') or [0.32, 0.110, 0.25])
bar_len, bar_wid = float(_size[0]), float(_size[1])
z_floor = float(_sp0[2])                                     # 상자 원점 = 홈 바닥 중앙
z_top = z_floor + float(_size[2])
result['cv'] = {'z_table': z_floor, 'z_shell_top': z_top, 'z_bar_top': z_top, 'bar_center_xy': c_bar.tolist(),
                'bar_axis_xy': u_bar.tolist(), 'bar_len': bar_len, 'bar_width': bar_wid, 'z_hook': z_top,
                'source': 'tray_slot_state'}
p0_item, q0_item, _ = item_state()
result['gt_item_init'] = p0_item.tolist()
log(f'하역 파지 입력: 홈 중심 {np.round(c_bar, 3).tolist()} · 바닥 z {z_floor:.3f} · 윗면 z {z_top:.3f} · 긴 축 {np.round(u_bar, 3).tolist()} → 책상 {desk_xy.tolist()} (z {args.desk_z:.2f})')
