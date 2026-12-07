"""슬립·IMU 노이즈 민감도 (sim2d, 미끄러운 구역 6개, EKF 끔/켬, 여러 시드).

    python tools/eval_sensitivity.py [--seeds 0 1 2 3 4] [--seconds 300]

조합: 슬립 배율 0.5/1/2 (IMU 1배), IMU 배율 0.5/2 (슬립 1배) — 1배/1배는 한 번만.
슬립 배율은 s 평균·표준편차와 η의 1에서 벗어난 정도·표준편차에, IMU 배율은 자이로 노이즈·바이어스·랜덤 워크·가속도 노이즈에 곱한다.
EKF 설정(ekf.py EkfParams)은 1배 기준 그대로 (필터가 실제 노이즈를 모르는 상황).
지표: 위치 RMSE (주행 기록 / 엔코더+자이로 / 스캔 정합), 스캔 정합 실패(RMSE > 1 m) 시드 수, 탐색률.
결과: reports/<날짜>_eval_sensitivity.json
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

COMBOS = [(0.5, 1.0), (1.0, 1.0), (2.0, 1.0), (1.0, 0.5), (1.0, 2.0)]     # (슬립 배율, IMU 배율)
KEYS = ("odom_rmse", "fused_rmse", "slam_rmse", "fused_yaw_rmse", "cov", "coll_static", "ekf_rejected")


def one(args):
    ss, isc, ekf, seed, seconds = args
    setup_logging("WARNING")
    r = sim2d.run(seconds, seed, AUTONOMY_DIR / f"sim2d_sens_{ss}_{isc}_{int(ekf)}_s{seed}.png", quiet=True, slip=6, ekf=ekf,
                  slip_scale=ss, imu_scale=isc)
    return {"slip_scale": ss, "imu_scale": isc, "ekf": ekf, "seed": seed, **{k: r.get(k) for k in KEYS}}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2, 3, 4])
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    t0 = time.time()
    jobs = [(ss, isc, ekf, seed, a.seconds) for ss, isc in COMBOS for ekf in (False, True) for seed in a.seeds]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(one, jobs))
    print("슬립배율 IMU배율 EKF | 주행기록 | 엔코더+자이로 (방향) | 스캔정합 | 정합실패 | 탐색률 | 벽막힘 | EKF거부")
    summary = []
    for ss, isc in COMBOS:
        for ekf in (False, True):
            rs = [r for r in rows if r["slip_scale"] == ss and r["imu_scale"] == isc and r["ekf"] == ekf]
            m = {k: float(np.mean([r[k] for r in rs if r[k] is not None])) if any(r[k] is not None for r in rs) else None for k in KEYS}
            m.update(slip_scale=ss, imu_scale=isc, ekf=ekf, fail=sum(r["slam_rmse"] > 1.0 for r in rs), n=len(rs))
            summary.append(m)
            print(f"  {ss:4.1f}   {isc:4.1f}  {'켬' if ekf else '끔'} | {m['odom_rmse']:6.1f} m | {m['fused_rmse']:5.2f} m ({m['fused_yaw_rmse']:4.1f}°) "
                  f"| {m['slam_rmse']:5.2f} m | {m['fail']}/{m['n']} | {m['cov']:.1%} | {m['coll_static']:5.1f} | {m['ekf_rejected'] if ekf else '-'}")
    out = Path("reports") / f"{time.strftime('%Y-%m-%d')}_eval_sensitivity.json"
    out.write_text(json.dumps({"seconds": a.seconds, "seeds": a.seeds, "rows": rows, "mean": summary}, ensure_ascii=False, indent=1))
    print(f"\n저장: {out} ({time.time() - t0:.0f}초)")


if __name__ == "__main__":
    main()
