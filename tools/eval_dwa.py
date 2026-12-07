"""궤도형 DWA 설정 비교 (sim2d, 여러 시드).

    python tools/eval_dwa.py [--seeds 0 1 2 3 4] [--seconds 300] [--surfaces off floor-ekf zones-ekf] [--variants base idle ...]

바닥(surface): off = 슬립 없음, floor-ekf = 궤도 슬립 + EKF, zones-ekf = 미끄러운 구역 6개 + EKF
DWA 설정(variant, dwa.py DWAFollower):
    base          기존
    idle          no_idle (경로가 있는데 정지를 최선으로 고르지 않음)
    idle+eta      + eta_spread 0.15 (회전 슬립 ±15 %로 굴린 궤적 중 가장 나쁜 여유로 충돌 검사)
    idle+eta+rot  + rot_pen 0.3 (장애물 가까이에서 큰 각속도 벌점)
지표: coll_static (벽·잔해에 막힌 이동), cov (탐색률), t90 (90 % 도달 시각), slam_rmse, 갇힘(탐색률 < 80 %) 수.
결과: reports/<날짜>_eval_dwa.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.autonomy import sim2d  # noqa: E402
from src.config import AUTONOMY_DIR, setup_logging  # noqa: E402

SURFACES = {"off": (None, False), "floor-ekf": (0, True), "zones-ekf": (6, True)}
VARIANTS = {"base": {}, "idle": {"no_idle": True}, "idle+eta": {"no_idle": True, "eta_spread": 0.15},
            "idle+eta+rot": {"no_idle": True, "eta_spread": 0.15, "rot_pen": 0.3}}
KEYS = ("coll_static", "cov", "t90", "slam_rmse", "t", "wedged", "stalls", "no_path")


def one(args):
    surf, var, seed, seconds = args
    setup_logging("WARNING")
    slip, ekf = SURFACES[surf]
    r = sim2d.run(seconds, seed, AUTONOMY_DIR / f"sim2d_dwa_{surf}_{var}_s{seed}.png", quiet=True, slip=slip, ekf=ekf,
                  dwa_kw=VARIANTS[var] or None)
    return {"surface": surf, "variant": var, "seed": seed, **{k: r.get(k) for k in KEYS}}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2, 3, 4])
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--surfaces", nargs="+", default=list(SURFACES), choices=list(SURFACES))
    ap.add_argument("--variants", nargs="+", default=list(VARIANTS), choices=list(VARIANTS))
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    t0 = time.time()
    jobs = [(s, v, seed, a.seconds) for s in a.surfaces for v in a.variants for seed in a.seeds]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(one, jobs))
    fmt = lambda x: "-" if x is None else (f"{x:.2f}" if isinstance(x, float) else str(x))
    print(" | ".join(("surface", "variant", "seed") + KEYS))
    for r in rows:
        print(" | ".join([r["surface"], r["variant"], str(r["seed"])] + [fmt(r[k]) for k in KEYS]))
    print("\n평균 (시드) — t90은 90 % 못 간 시드를 제외한 평균, stuck = 탐색률 80 % 미만 시드 수")
    summary = {}
    for s in a.surfaces:
        for v in a.variants:
            rs = [r for r in rows if r["surface"] == s and r["variant"] == v]
            t90 = [r["t90"] for r in rs if r["t90"] is not None and not math.isnan(r["t90"])]
            m = {"coll_static": float(np.mean([r["coll_static"] for r in rs])), "cov": float(np.mean([r["cov"] for r in rs])),
                 "t90": float(np.mean(t90)) if t90 else float("nan"), "t90_n": len(t90),
                 "slam_rmse": float(np.mean([r["slam_rmse"] for r in rs])), "stuck": sum(r["cov"] < 0.8 for r in rs)}
            summary[f"{s}/{v}"] = m
            print(f"{s:10s} {v:13s} 벽 막힘 {m['coll_static']:6.1f}  탐색률 {m['cov']:.1%}  t90 {m['t90']:5.0f}초 ({m['t90_n']}/{len(rs)})"
                  f"  slam {m['slam_rmse']:.2f} m  갇힘 {m['stuck']}")
    out = Path("reports") / f"{time.strftime('%Y-%m-%d')}_eval_dwa.json"
    out.write_text(json.dumps({"seconds": a.seconds, "seeds": a.seeds, "variants": VARIANTS, "rows": rows, "mean": summary},
                              ensure_ascii=False, indent=1))
    print(f"\n저장: {out} ({time.time() - t0:.0f}초)")


if __name__ == "__main__":
    main()
