"""transport_trace_downsampled.csv → pitch_z_transport.png (A/B 운반 중 범퍼 피치·높이)."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
plt.rcParams['font.family'] = 'NanumGothic'
rows = list(csv.DictReader(open(HERE / 'transport_trace_downsampled.csv', encoding='utf-8')))
labels = {'A': ('A 기존 (USD 자세 · IK 240Hz · min-jerk)', '#888888'),
          'B': ('B 수정 (PhysX 자세 · IK 120Hz · 가감속+정속)', '#1f6fd1')}
fig, ax = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
for cond, (lab, color) in labels.items():
    r = [x for x in rows if x['cond'] == cond]
    t = [float(x['t_transport_sim_s']) for x in r]
    p = [float(x['bumper_pitch_deg']) for x in r]
    z = [float(x['bumper_z_m']) * 100 for x in r]
    ax[0].plot(t, p, color=color, label=f'{lab} (표본 n={len(r)}, 1/15 다운샘플)')
    ax[1].plot(t, z, color=color)
    ax[0].plot(t[-1], p[-1], 'x', color=color, ms=10)
    ax[1].plot(t[-1], z[-1], 'x', color=color, ms=10)
ax[1].axhline(58.1, ls='--', color='r', lw=0.8, label='낙하 감지 기준 (들기 직후 -5cm)')
ax[0].set_ylabel('범퍼 피치 [deg]')
ax[1].set_ylabel('범퍼 높이 [cm]')
ax[1].set_xlabel('운반 시작 후 시뮬레이션 시간 [s]  (x = 낙하 감지로 중단)')
ax[0].legend(fontsize=8)
ax[1].legend(fontsize=8)
for a in ax:
    a.grid(alpha=0.3)
fig.suptitle('협동 범퍼 운반: 그리퍼 사이에서 범퍼가 앞으로 회전(피치)하며 처짐')
fig.tight_layout()
fig.savefig(HERE / 'pitch_z_transport.png', dpi=110)
