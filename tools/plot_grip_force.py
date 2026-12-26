#!/usr/bin/env python3
"""Plot grip force vs Goal Current (docs/grip_force_calibration.md data, 2026-12-26).

  python3 tools/plot_grip_force.py out.png
"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# goal current [mA], scale [g]; 1 kg kitchen scale, finger gap about 72 mm
I = np.array([35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100])
G = np.array([287, 340, 363, 455, 464, 514, 623, 635, 713, 734, 826, 876, 906, 899])
F = G * 9.81 / 1000
FIT = I <= 95
SERIES, TEXT, TEXT2, GRID = '#257de0', '#191919', '#666666', '#e6e6e6'

a, b = np.polyfit(I[FIT], F[FIT], 1)
i0 = -b / a

plt.rcParams.update({'font.family': ['Noto Sans CJK JP', 'DejaVu Sans'],
                     'font.size': 10, 'axes.edgecolor': TEXT2, 'axes.labelcolor': TEXT,
                     'xtick.color': TEXT2, 'ytick.color': TEXT2})
fig, ax = plt.subplots(figsize=(7.2, 4.4), dpi=110)
ax.grid(True, color=GRID, lw=0.8)
ax.set_axisbelow(True)
for s in ('top', 'right'):
    ax.spines[s].set_visible(False)

ax.axvspan(0, 33, color='#f2f2f2', lw=0)
ax.text(16.5, 5.2, '손가락이 안 움직이거나\n미끄러짐 (20–30 mA)', ha='center', va='center', color=TEXT2, fontsize=9)
ax.axhline(9.81, color=TEXT2, lw=1, ls=(0, (2, 3)))
ax.text(36, 9.95, '저울 한계 1 kg (9.8 N)', color=TEXT2, fontsize=9, va='bottom')

x = np.linspace(i0, 112, 50)
ax.plot(x, a * x + b, color=TEXT2, lw=2, ls=(0, (6, 4)), zorder=2)
ax.text(66, 3.0, f'점선: 직선 근사 (35–95 mA)\nF ≈ {a:.3f} × (I − {i0:.0f}) N', color=TEXT, fontsize=9.5)

ax.plot(I, F, 'o', ms=8, color=SERIES, mec='white', mew=2, zorder=3)
ax.plot([105], [9.81], marker='^', ms=9, color='white', mec=SERIES, mew=2, zorder=3, clip_on=False)
ax.annotate('105 mA: 한계 초과', (105, 9.81), xytext=(97, 7.6), color=TEXT, fontsize=9,
            arrowprops=dict(arrowstyle='-', color=TEXT2, lw=1))
for i_, f_ in ((35, F[0]), (60, F[5]), (95, F[12])):
    ax.annotate(f'{f_:.1f} N', (i_, f_), xytext=(0, -16), textcoords='offset points',
                ha='center', color=TEXT, fontsize=9)

ax.set_xlim(0, 112)
ax.set_ylim(0, 11)
ax.set_xlabel('목표 전류 (Goal Current) [mA]')
ax.set_ylabel('손끝 파지력 [N]')
ax.set_title('RH-P12-RN(A) 파지력 vs 목표 전류  (손가락 간격 약 72 mm, 2026-12-26)',
             loc='left', color=TEXT, fontsize=11)
fig.tight_layout()
fig.savefig(sys.argv[1] if len(sys.argv) > 1 else 'grip_force.png')
print(f'fit: F = {a:.4f} * I + {b:.3f}  (zero at {i0:.1f} mA)')
