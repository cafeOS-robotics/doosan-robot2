#!/usr/bin/env python3
"""Plot a gripper_squeeze_test.py log: current vs gap, and current vs position error.

usage: plot_squeeze.py <squeeze.log> [out.png]
"""
import json
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

GOAL_CURRENT = 661
INK, MUTED, GRID = '#1f2328', '#6e7781', '#d0d7de'
BLUE, ORANGE = '#2f6fdd', '#d9772b'


def load(path):
    rows = []
    for line in open(path, encoding='utf-8'):
        if line.startswith('{"goal"'):
            r = json.loads(line)
            if 'step_gap' in r:
                rows.append(r)
    return rows


def style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelcolor=INK)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def main():
    rows = load(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else 'squeeze.png'
    import glob
    from matplotlib import font_manager
    for path in glob.glob('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'):
        font_manager.fontManager.addfont(path)  # .ttc is not auto-registered
    names = {f.name for f in font_manager.fontManager.ttflist}
    cjk = [n for n in ('Noto Sans CJK JP', 'Noto Sans CJK KR') if n in names]
    plt.rcParams['font.family'] = cjk + ['DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False

    gap = np.array([r['pos_gap'] for r in rows])
    cur = np.array([r['current'] for r in rows])
    err = np.array([r['err'] for r in rows])
    loaded = err >= 1
    sat = cur >= 0.95 * GOAL_CURRENT
    fit = loaded & ~sat
    slope = float(np.sum(err[fit] * cur[fit]) / np.sum(err[fit] ** 2))  # through origin

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 4.8), dpi=130)
    fig.suptitle('RH-P12-RN(A) 2 cm 스펀지 압착 시험 (전류 기반 위치 모드, Goal Current 661 mA)',
                 color=INK, fontsize=12)

    # Left: current vs actual gap (closing to the right)
    a1.axhline(GOAL_CURRENT, color=MUTED, linestyle='--', linewidth=1)
    a1.text(24.8, GOAL_CURRENT + 12, 'Goal Current 661 mA', color=MUTED, fontsize=9)
    a1.axvspan(17.4, gap.min() - 0.5, color=BLUE, alpha=0.06)
    a1.text(17.2, 40, '스펀지 접촉 구간', color=BLUE, fontsize=9)
    a1.plot(gap, cur, color=BLUE, linewidth=2, marker='o', markersize=5)
    a1.plot(gap[sat], cur[sat], linestyle='none', marker='o', markersize=8,
            markerfacecolor='none', markeredgecolor=ORANGE, markeredgewidth=1.6)
    a1.annotate('8.4 mm에서 정지\n(전류 상한)', xy=(gap[sat][-1], cur[sat][-1]),
                xytext=(12.5, 600), color=ORANGE, fontsize=9,
                arrowprops=dict(arrowstyle='->', color=ORANGE))
    a1.set_xlim(25.5, gap.min() - 0.8)
    a1.set_ylim(-30, 720)
    a1.set_xlabel('실제 손가락 간격 (mm, 보정 +11 pulse)  →  닫힘', color=INK)
    a1.set_ylabel('Present Current (mA)', color=INK)
    a1.set_title('간격에 따른 전류', color=INK, fontsize=11, loc='left')
    style(a1)

    # Right: current vs position error
    x = np.linspace(0, err.max() + 1, 50)
    a2.plot(x, slope * x, color=MUTED, linestyle='--', linewidth=1,
            label=f'비례 근사: {slope:.0f} mA / pulse')
    a2.axhline(GOAL_CURRENT, color=MUTED, linestyle=':', linewidth=1)
    a2.scatter(err[~sat], cur[~sat], color=BLUE, s=36, zorder=3, label='측정값')
    a2.scatter(err[sat], cur[sat], color=ORANGE, s=44, zorder=3, label='상한 도달 (근사 제외)')
    a2.set_xlim(-0.5, err.max() + 1)
    a2.set_ylim(-30, 720)
    a2.set_xlabel('위치 오차 = 목표 − 현재 (pulse, 1 mm ≈ 6 pulse)', color=INK)
    a2.set_ylabel('Present Current (mA)', color=INK)
    a2.set_title('위치 오차에 따른 전류 (P 제어 = 스프링)', color=INK, fontsize=11, loc='left')
    a2.legend(frameon=False, fontsize=9, loc='lower right')
    style(a2)

    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out)
    print(f'saved {out}  slope {slope:.1f} mA/pulse  points {len(rows)}')


if __name__ == '__main__':
    main()
