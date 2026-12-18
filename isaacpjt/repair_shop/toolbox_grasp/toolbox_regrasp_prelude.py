# 재파지 prelude (--return-to-shelf · PHASE == 'regrasp').
# 홈에 걸려 기울어 앉은 상자를 놓은 채 로봇 트레이를 스캔해 기울기를 분석했고(scan_slot_tilt), 낮은 쪽을 집어
# 살짝 들었다가 같은 홈에 다시 내려놓는다. 파지·들기·내려놓기는 기존 시퀀스('5) 판정' 이하)를 그대로 쓴다.
# 입력: REGRASP = scan_slot_tilt() 결과 + 'shift_u'(긴 변 방향 파지 이동량 m).
args.elbow_up = False                                        # 팔이 이미 홈 위에 있음
args.lift = float(args.regrasp_lift)                         # 살짝만 든다
_sp0, _sq0 = world_pose(slots[slot_name])
_sp0 = np.array(_sp0, float)
_Rs0 = _quat_to_rotm(_sq0)
_ux, _uy = _Rs0[:, 0], _Rs0[:, 1]
u_bar = _ux[:2] / np.linalg.norm(_ux[:2])
_shift = float(REGRASP['shift_u'])
_uc = float(np.clip(REGRASP.get('u_center', 0.0), -0.12, 0.12))
_vc = float(np.clip(REGRASP.get('v_center', 0.0), -0.12, 0.12))
c_bar = _sp0[:2] + u_bar * (_uc + _shift) + _uy[:2] * _vc       # 스캔으로 잰 상자 실제 위치 + 낮은 쪽 이동 (홈 중심이 아님)
_size = (item_cfg.get('fallback_size') or [0.32, 0.110, 0.25])
bar_len, bar_wid = float(_size[0]), float(_size[1])
_box_h = float(_size[2])
z_top = float(_sp0[2]) + max(0.5 * _box_h, float(REGRASP['h_top_at_shift']))   # 스캔으로 잰 파지 위치의 윗면 높이
# 파지 높이는 상자 바닥 기준 (높이 - 파지 깊이) 로 고정 → z_table 을 그에 맞게 둔다 (내려놓을 때 바닥 높이 계산에 쓰임)
result['cv'] = {'z_table': z_top - _box_h, 'z_shell_top': z_top, 'z_bar_top': z_top, 'bar_center_xy': c_bar.tolist(),
                'bar_axis_xy': u_bar.tolist(), 'bar_len': bar_len, 'bar_width': bar_wid, 'z_hook': z_top,
                'source': 'robot_tray_scan'}
table_z_guess = float(_sp0[2])
p0_item, q0_item, _ = item_state()
result['gt_item_init'] = p0_item.tolist()
log(f'재파지 입력: 파지 중심 {np.round(c_bar, 3).tolist()} (긴 변 방향 {_shift * 1000:+.0f} mm) · 윗면 z {z_top:.3f} · 기울기 {REGRASP["tilt_deg"]:.1f}°')
