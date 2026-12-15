"""호스트 로컬 Run 디렉터리(/tmp/coop_fix_runs)에서 공유용 요약(results.csv, runs/*)을 만든다.

사용: python3 build_results.py [--src /tmp/coop_fix_runs] [--out .]
원본 로그·스냅·trace 는 복사하지 않는다 (metadata.json, summary.json, 시계열을 뺀 coop_diag.json 만).
"""
import argparse, csv, glob, json, os, shutil

# 라벨 → 설정 설명 (시험 조건; 코드 변경 이력은 report.md 참고)
SETTINGS = {
    'M1': ('stand', 0.42, 1.24, 'no', 'N/A'),
    'M2': ('seg 근접', 0.42, 1.24, 'no', 'N/A'), 'M3': ('seg 원거리', 0.42, 1.24, 'no', 'N/A'),
    'M4': ('seg+중앙크롭', 0.42, 1.24, 'no', 'N/A'), 'M5': ('seg+정지확인', 0.42, 1.24, 'no', 'N/A'),
    'M6': ('seg+2차측정', 0.42, 1.24, 'no', 'N/A'), 'M7': ('seg+2차측정', 0.42, 1.24, 'no', 'N/A'),
    'M8': ('seg+기록', 0.42, 1.24, 'no', 'N/A'), 'M9': ('seg+기록', 0.42, 1.24, 'no', 'N/A'),
    'M10': ('seg+시계열', 0.42, 1.24, 'no', 'N/A'),
    'R1': ('seg', 0.42, 1.32, 'no', 'N/A'), 'R2': ('seg', 0.42, 1.32, 'no', 'N/A'), 'R3': ('seg', 0.42, 1.32, 'no', 'N/A'),
    'D1': ('seg', 0.42, 1.32, 'no', 'N/A'), 'D2': ('seg', 0.42, 1.32, 'yes(IK실패로 미적용)', 'N/A'),
    'D3': ('seg', 0.55, 1.32, 'yes', 'N/A'),
    'F1': ('seg', 0.55, 1.32, 'yes', 'N/A'), 'F2': ('seg', 0.55, 1.32, 'yes', 'N/A'), 'F3': ('seg', 0.55, 1.32, 'yes', 'N/A'),
    'G1': ('seg', 0.55, 1.32, 'yes', 0.7), 'G2': ('seg', 0.55, 1.32, 'yes', 0.7), 'G3': ('seg', 0.55, 1.32, 'yes', 0.7),
    'H1': ('seg', 0.55, 1.24, 'yes', 0.7), 'H2': ('seg', 0.55, 1.24, 'yes', 0.7), 'H3': ('seg', 0.55, 1.24, 'yes', 0.7),
    'T4': ('seg', 0.55, 1.24, 'yes', 0.7), 'T1': ('seg', 0.55, 1.24, 'yes', 0.7), 'T2': ('seg', 0.55, 1.24, 'yes', 0.7), 'T3': ('seg', 0.55, 1.24, 'yes', 0.7),
}
COLS = ['label', 'run_id8', 'experiment', 'status', 'exit_code', 'bumper_prior', 'observe_dist_m', 'half_flank_m',
        'approach_via_above', 'descent_speed_rad_s', 'seg_conf', 'neck_err_neg_mm', 'neck_err_pos_mm', 'span_err_mm',
        'bumper_gt_max_disp_observe_mm', 'bumper_gt_max_disp_observe_tilt_deg', 'bumper_gt_max_disp_any_mm',
        'lift_dz_mm', 'stall_L_rad', 'stall_F_rad', 'place_dxy_mm', 'place_dz_mm', 'place_tilt_deg',
        'sim_time_end_s', 'wall_after_cmd_s']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', default='/tmp/coop_fix_runs')
    ap.add_argument('--out', default=os.path.dirname(os.path.abspath(__file__)))
    a = ap.parse_args()
    rows = []
    for exp in ('coop_marker_grasp', 'coop_marker_transport'):
        for r in sorted(glob.glob(os.path.join(a.src, exp, 'run_*'))):
            md = json.load(open(os.path.join(r, 'metadata.json')))
            try:
                res = json.load(open(os.path.join(r, 'artifacts', 'result.json')))
            except Exception:
                res = {}
            try:
                d = json.load(open(os.path.join(r, 'artifacts', 'coop_diag.json')))
            except Exception:
                d = {}
            label = (res.get('label') or '').split('_')[0]
            rid = r[-8:]
            t = d.get('gt_bumper_track') or {}
            obs = [t[k] for k in ('observe_move', 'observe_capture') if isinstance(t.get(k), dict)]
            anyd = [v for k, v in t.items() if isinstance(v, dict) and 'max_disp_mm' in v]
            m = d.get('marker_detect') or {}
            st = d.get('stall') or {}
            pc = d.get('place_check') or {}
            s = SETTINGS.get(label, ('', '', '', '', ''))
            rows.append({
                'label': label, 'run_id8': rid, 'experiment': exp, 'status': res.get('status', md.get('status')),
                'exit_code': md.get('exit_code'), 'bumper_prior': s[0], 'observe_dist_m': s[1], 'half_flank_m': s[2],
                'approach_via_above': s[3], 'descent_speed_rad_s': s[4],
                'seg_conf': (d.get('bumper_seg') or {}).get('conf'),
                'neck_err_neg_mm': (m.get('eval_neck_err_mm') or {}).get('neg'),
                'neck_err_pos_mm': (m.get('eval_neck_err_mm') or {}).get('pos'),
                'span_err_mm': m.get('span_err_mm'),
                'bumper_gt_max_disp_observe_mm': max([v['max_disp_mm'] for v in obs]) if obs else None,
                'bumper_gt_max_disp_observe_tilt_deg': max([v['max_tilt_deg'] for v in obs]) if obs else None,
                'bumper_gt_max_disp_any_mm': max([v['max_disp_mm'] for v in anyd]) if anyd else None,
                'lift_dz_mm': (d.get('lift_end') or {}).get('dz_mm'),
                'stall_L_rad': (st.get('L') or {}).get('finger_rad'), 'stall_F_rad': (st.get('F') or {}).get('finger_rad'),
                'place_dxy_mm': pc.get('dxy_mm'), 'place_dz_mm': pc.get('dz_mm'), 'place_tilt_deg': pc.get('tilt_deg'),
                'sim_time_end_s': res.get('sim_time_end_s'), 'wall_after_cmd_s': res.get('wall_after_cmd_s'),
            })
            dst = os.path.join(a.out, 'runs', f'{exp}', f'{label}_{rid}')
            os.makedirs(dst, exist_ok=True)
            for f in ('metadata.json', 'summary.json'):
                if os.path.exists(os.path.join(r, f)):
                    shutil.copy(os.path.join(r, f), dst)
            if d:
                d2 = json.loads(json.dumps(d))
                if isinstance(d2.get('gt_bumper_track'), dict):
                    d2['gt_bumper_track'].pop('_series', None)
                json.dump(d2, open(os.path.join(dst, 'coop_diag_no_series.json'), 'w'), ensure_ascii=False, indent=1)
    with open(os.path.join(a.out, 'results.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        for row in rows:
            w.writerow({k: ('' if row.get(k) is None else row.get(k)) for k in COLS})
    print(len(rows), 'runs ->', os.path.join(a.out, 'results.csv'))


if __name__ == '__main__':
    main()
