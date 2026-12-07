"""포트폴리오 요약 그림 (reports/img/summary_results.png). 수치는 docs/worklog/autonomy.md의 표에서 옮겨 온 것이다.

    python tools/make_summary_figure.py
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
OUT = Path(__file__).resolve().parent.parent / "reports" / "img" / "summary_results.png"

plt.rcParams.update({"font.size": 10, "axes.edgecolor": GRID, "axes.labelcolor": MUTED, "xtick.color": MUTED,
                     "ytick.color": MUTED, "text.color": INK, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(1, 3, figsize=(15, 4.6), gridspec_kw={"width_ratios": [1.5, 1.1, 1.0]})


def bar_labels(a, bars, fmt, color=INK):
    for b in bars:
        a.text(b.get_x() + b.get_width() / 2, b.get_height(), fmt(b.get_height()), ha="center", va="bottom", fontsize=8.5, color=color)


# A. 위치 오차: 주행 기록(odometry)만 vs 스캔 정합 — 녹화 7개 (평균 오차, m, 로그 축)
a = ax[0]
rec = ["12-02\n15:03", "12-02\n15:07", "12-02\n15:31", "12-03\n20:16", "12-03\n21:04", "12-03\n22:02", "12-03\n23:20"]
odom = [1.42, 2.19, 10.53, 27.65, 16.32, 16.43, 19.68]
slam = [0.24, 0.05, 0.50, 0.25, 0.30, 0.66, 0.33]
x = range(len(rec))
w = 0.38
b1 = a.bar([i - w / 2 - 0.01 for i in x], odom, w, color=ORANGE, label="Odometry only")
b2 = a.bar([i + w / 2 + 0.01 for i in x], slam, w, color=BLUE, label="Scan matching (SLAM)")
a.set_yscale("log")
a.set_ylim(0.03, 60)
a.set_xticks(list(x), rec, fontsize=8)
a.set_ylabel("mean pose error (m, log scale)")
a.set_title("Pose error per recording: 0.05-0.66 m vs 1.4-27.7 m", loc="left", fontsize=10.5)
bar_labels(a, b1, lambda v: f"{v:.1f}", MUTED)
bar_labels(a, b2, lambda v: f"{v:.2f}", MUTED)
a.legend(frameon=False, fontsize=8.5, loc="upper left")
a.yaxis.grid(True, color=GRID, lw=0.8)
a.set_axisbelow(True)

# B. 탐색 완료 시간 (초): 단계별 Unity 주행
b = ax[1]
names = ["Stage 2\n(pure pursuit)", "Stage 3\nrun 1", "Stage 3\nrun 2", "Stage 3\nrun 3", "+ loop closure\nPython-driven"]
secs = [1138, 626, 675, 505, 498]
cols = [ORANGE, BLUE, BLUE, BLUE, BLUE]
bars = b.bar(range(5), secs, 0.62, color=cols)
b.set_xticks(range(5), names, fontsize=8)
b.set_ylabel("time to finish exploration (s)")
b.set_title("Exploration time: 1138 s -> 498 s", loc="left", fontsize=10.5)
bar_labels(b, bars, lambda v: f"{v:.0f}", MUTED)
b.yaxis.grid(True, color=GRID, lw=0.8)
b.set_axisbelow(True)

# C. 거짓 군집 (정답 근처가 아닌 군집, 녹화 3개 합계)
c = ax[2]
steps = ["every cluster\n(>=5 obs)", ">=40 obs", ">=40 obs\n+ skip < 3 m"]
fp = [38, 3, 1]
bars = c.bar(range(3), fp, 0.55, color=[ORANGE, BLUE, BLUE])
c.set_xticks(range(3), steps, fontsize=8)
c.set_ylabel("clusters with no survivor nearby")
c.set_title("False clusters: 38 -> 1 (17/24 found, unchanged)", loc="left", fontsize=10.5)
bar_labels(c, bars, lambda v: f"{v:.0f}", MUTED)
c.yaxis.grid(True, color=GRID, lw=0.8)
c.set_axisbelow(True)

fig.tight_layout()
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150)
print(OUT)
