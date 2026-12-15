"""results.csv → 마커 관측 중 범퍼 이동량(GT, 평가 전용)과 손잡이 위치 오차 비교 그래프."""
import csv, os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
for _f in ('/usr/share/fonts/truetype/nanum/NanumBarunGothic.ttf', '/usr/share/fonts/truetype/nanum/NanumGothic.ttf'):
    if os.path.exists(_f):
        fm.fontManager.addfont(_f)
        plt.rcParams['font.family'] = fm.FontProperties(fname=_f).get_name()
        break
plt.rcParams['axes.unicode_minus'] = False

here = os.path.dirname(os.path.abspath(__file__))
rows = [r for r in csv.DictReader(open(os.path.join(here, 'results.csv'), encoding='utf-8'))]
rows = [r for r in rows if r['bumper_gt_max_disp_observe_mm'] not in ('', None)]
lab = [f"{r['label']}" for r in rows]
disp = [float(r['bumper_gt_max_disp_observe_mm']) for r in rows]
neck = [max(float(r['neck_err_neg_mm']), float(r['neck_err_pos_mm'])) if r['neck_err_neg_mm'] != '' else float('nan') for r in rows]
fail = [r['status'] not in ('DIAG_DONE', 'PASS') for r in rows]
col = ['#c0392b' if f else ('#2f7d4f' if d < 1.5 else '#d98e04') for f, d in zip(fail, disp)]
fig, ax = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
x = range(len(rows))
ax[0].bar(x, [max(d, 0.05) for d in disp], color=col)
ax[0].set_yscale('log'); ax[0].axhline(1.5, color='k', ls='--', lw=0.8)
ax[0].set_ylabel('마커 관측 중 범퍼 최대 이동 [mm]\n(시뮬레이터 정답 · 평가 전용 · 로그축)')
ax[0].set_title(f'마커 관측 중 범퍼가 밀린 양 (n={len(rows)}회, 점선 1.5 mm = 합격 기준 · 초록 통과 / 주황 초과 / 빨강 실패)')
ax[1].bar(x, [0 if n != n else n for n in neck], color=col)
ax[1].set_ylabel('손잡이 위치 오차 최대 [mm]\n(정답 대비 · 평가 전용)')
ax[1].set_xticks(list(x)); ax[1].set_xticklabels(lab, rotation=60)
ax[1].set_xlabel('시험 (왼쪽 → 오른쪽: 시간순. 전환점 = D3 에서 관측 거리 0.55 m + 위 경유 접근 적용, G 에서 하강 속도 제한)')
for a in ax: a.grid(axis='y', alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(here, 'bumper_disp_by_run.png'), dpi=130)
print('saved', len(rows))
