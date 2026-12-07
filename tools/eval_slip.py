"""궤도 슬립 모델 + EKF 위치 오차 비교 (sim2d, 여러 시드) + 그래프.

    python tools/eval_slip.py [--seeds 0 1 2 3 4] [--seconds 300] [--configs off floor floor-ekf zones zones-ekf]

설정:
    off        슬립 모델 끔 (기존: 주행 기록 = 실제 이동 + 노이즈)
    floor      궤도 슬립 + IMU, 보통 바닥만 (미끄러운 구역 0개), 스캔 정합 예측 = 주행 기록
    floor-ekf  위와 같고 스캔 정합 예측 = EKF (엔코더 전진 + 자이로 회전, 정합 결과로 보정)
    zones      궤도 슬립 + IMU, 미끄러운 구역 6개
    zones-ekf  위 + EKF
지표 (스캔마다 시간 기준, 제자리 회전 포함): 위치·방향 RMSE — 주행 기록 / 엔코더+자이로 적분 / 스캔 정합.
결과: reports/<날짜>_eval_slip.json, reports/<날짜>_ekf_rmse.png, reports/<날짜>_ekf_timeline.png
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.autonomy import sim2d  # noqa: E402
from src.config import AUTONOMY_DIR, setup_logging  # noqa: E402

CONFIGS = {"off": (None, False), "floor": (0, False), "floor-ekf": (0, True), "zones": (6, False), "zones-ekf": (6, True)}
KEYS = ("odom_rmse", "fused_rmse", "slam_rmse", "odom_yaw_rmse", "fused_yaw_rmse", "slam_yaw_rmse",
        "slip_time", "cov", "collisions", "ekf_updates", "ekf_rejected")
# 범주 색: 기본 팔레트 1~4번 슬롯 순서 고정 (dataviz references/palette.md)
COLORS = {"odom": "#257de0", "fused": "#f47230", "slam": "#00b894", "ekf": "#f2a600"}
LABELS = {"odom": "Wheel odometry", "fused": "Odometry + gyro", "slam": "Scan matching", "ekf": "EKF + scan matching"}


def one(args):
    cfg, seed, seconds = args
    setup_logging("WARNING")
    slip, ekf = CONFIGS[cfg]
    r = sim2d.run(seconds, seed, AUTONOMY_DIR / f"sim2d_slip_{cfg}_s{seed}.png", quiet=True, slip=slip, ekf=ekf)
    return {"config": cfg, "seed": seed, **{k: r.get(k) for k in KEYS}}, r.get("series")


def methods(rows, surf):
    """표면(floor/zones)별 방법 4개의 시드별 위치 RMSE. 엔코더·엔코더+자이로는 EKF 실행에서(같은 경로) 잼."""
    base = {r["seed"]: r for r in rows if r["config"] == surf}
    ekf = {r["seed"]: r for r in rows if r["config"] == f"{surf}-ekf"}
    seeds = sorted(set(base) & set(ekf))
    return seeds, {"odom": [ekf[s]["odom_rmse"] for s in seeds], "fused": [ekf[s]["fused_rmse"] for s in seeds],
                   "slam": [base[s]["slam_rmse"] for s in seeds], "ekf": [ekf[s]["slam_rmse"] for s in seeds]}


def plot(rows, series, out_rmse: Path, out_time: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#9c9c9c", "axes.labelcolor": "#333", "xtick.color": "#555", "ytick.color": "#555"})
    surfs = [s for s in ("floor", "zones")
             if any(r["config"] == f"{s}-ekf" for r in rows) and any(r["config"] == s for r in rows)]   # 비교 기준(EKF 없음)도 있어야 그림
    if not surfs:
        return
    # 1) 위치 RMSE: 시드 점 + 평균 막대. 단위가 수십 m와 1 m 미만으로 갈려 축을 하나로 두면 작은 값이 안 보임 → 로그 축 하나
    fig, axes = plt.subplots(1, len(surfs), figsize=(5.2 * len(surfs), 4.2), sharey=True, squeeze=False)
    for ax, surf in zip(axes[0], surfs):
        seeds, m = methods(rows, surf)
        for i, k in enumerate(m):
            v = np.array(m[k], float)
            mean = float(v.mean())
            ax.bar(i, mean, width=0.6, color=COLORS[k], edgecolor="white", linewidth=2, zorder=2)
            ax.scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=22, color="#333", zorder=3, linewidths=0)
            ax.text(i, max(mean, float(v.max())) * 1.3, f"{mean:.2f} m", ha="center", va="bottom", fontsize=9, color="#333")   # 시드 점 위
        ax.set_yscale("log")
        ax.set_ylim(top=max(max(m[k]) for k in m) * 4)          # 라벨이 패널 제목과 겹치지 않게
        ax.set_xticks(range(4), [LABELS[k].replace(" + ", "\n+ ") for k in m], fontsize=8.5)
        ax.set_title({"floor": "Normal floor (track slip only)", "zones": "6 slippery zones"}[surf] + f"  (n={len(seeds)} seeds)", fontsize=10)
        ax.grid(axis="y", color="#e5e5e5", zorder=0)
    axes[0][0].set_ylabel("Position RMSE (m, log scale)")
    fig.suptitle("Tracked robot localization error, sim2d 300 s (bar = mean, dots = seeds)", fontsize=11)
    fig.tight_layout()
    fig.savefig(out_rmse, dpi=150)
    plt.close(fig)
    # 2) 시간별 위치 오차: 슬립 없는 EKF 비교에서 주행 기록 대비 차이가 가장 큰 시드 하나 (floor 우선)
    surf = surfs[0]
    cand = [(r["seed"]) for r in rows if r["config"] == surf and (surf, r["seed"]) in series and (f"{surf}-ekf", r["seed"]) in series]
    if not cand:
        return
    seed = max(cand, key=lambda s: next(r["slam_rmse"] for r in rows if r["config"] == surf and r["seed"] == s))
    a, b = series[(surf, seed)], series[(f"{surf}-ekf", seed)]
    fig, ax = plt.subplots(figsize=(8, 4))
    for k, src in (("odom", b["odom"]), ("fused", b["fused"]), ("slam", a["slam"]), ("ekf", b["slam"])):
        t = np.arange(len(src)) * 0.1
        ax.plot(t, np.maximum(src, 1e-3), color=COLORS[k], linewidth=2, label=LABELS[k])
    ax.set_yscale("log")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position error (m, log scale)")
    ax.set_title(f"Position error over time — {surf}, seed {seed} (scan matching without EKF = separate run, own path)", fontsize=10)
    ax.grid(axis="y", color="#e5e5e5")
    ax.legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(out_time, dpi=150)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2, 3, 4])
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--configs", nargs="+", default=list(CONFIGS), choices=list(CONFIGS))
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    t0 = time.time()
    jobs = [(c, s, a.seconds) for c in a.configs for s in a.seeds]
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(one, jobs))
    rows = [r for r, _ in res]
    series = {(r["config"], r["seed"]): s for r, s in res if s}
    fmt = lambda v: "-" if v is None else (f"{v:.2f}" if isinstance(v, float) else str(v))
    print(" | ".join(("config", "seed") + KEYS))
    for r in rows:
        print(" | ".join([r["config"], str(r["seed"])] + [fmt(r[k]) for k in KEYS]))
    print("\n평균 (시드)")
    summary = {}
    for c in a.configs:
        rs = [r for r in rows if r["config"] == c]
        summary[c] = {k: float(np.mean([r[k] for r in rs])) for k in KEYS if all(r[k] is not None for r in rs)}
        print(c, {k: round(v, 2) for k, v in summary[c].items()})
    day = time.strftime('%Y-%m-%d')
    out = Path("reports") / f"{day}_eval_slip.json"
    out.write_text(json.dumps({"seconds": a.seconds, "seeds": a.seeds, "rows": rows, "mean": summary}, ensure_ascii=False, indent=1))
    plot(rows, series, Path("reports") / f"{day}_ekf_rmse.png", Path("reports") / f"{day}_ekf_timeline.png")
    print(f"\n저장: {out}, 그래프 reports/{day}_ekf_*.png ({time.time() - t0:.0f}초)")


if __name__ == "__main__":
    main()
