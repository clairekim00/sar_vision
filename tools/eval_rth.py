"""출발점 복귀(Return-to-Home) 평가 (sim2d, 여러 시드).

    python tools/eval_rth.py [--seeds 0 1 2 3 4] [--jobs 4]

설정:
    time        시간 한도 240초 (시뮬 상한 400초)
    time-slip   같은 시간 한도 + 궤도 슬립(구역 6개) + EKF
    found       조난자 8명 + 거짓 잔해 8개, 의심 위치 확인 켬, 신고 인원 = 실제 인원, 시간 한도 600초 (상한 800초)
    found-verify  found + 확인 때 판정(verify): 바라보는 동안 덜 잡힌 자리는 재확인 통과해야 확정
    explored    시간·인원 조건 없음: 탐색이 끝나면 복귀 (상한 900초)
지표: 복귀 이유, 출발점 도착 여부·시각, 한도 안 도착, 정답 기준 출발점과 거리, 예상 복귀 시간 vs 실제, 복귀 주행 거리, 탐색률, 생존자 확정 수.
결과: reports/<날짜>_eval_rth.json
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

CONFIGS = {
    "time": dict(seconds=400, mission_time=240),
    "time-slip": dict(seconds=400, mission_time=240, slip=6, ekf=True),
    "found": dict(seconds=800, mission_time=600, people=True, check=True),
    "found-verify": dict(seconds=800, mission_time=600, people=True, check=True, verify=True),   # 확인 때 판정: 거짓 확정으로 일찍 복귀 막기 (2026-12-21)
    "explored": dict(seconds=900),
    "time-park": dict(seconds=400, mission_time=240, park=(4.0, 0.0)),     # 복귀 뒤 출발점에서 4 m 옆으로 주차 (2026-12-08)
}
KEYS = ("rth_reason", "home_how", "t_return", "t_home", "home", "in_time", "home_err", "eta", "return_dist", "cov", "found", "people", "false_conf", "found_ret", "false_ret", "coll_static", "park_how", "park_err")


def one(args):
    name, seed = args
    setup_logging("WARNING")
    r = sim2d.run(seed=seed, out=AUTONOMY_DIR / f"sim2d_rth_{name}_s{seed}.png", quiet=True, rth=True, **CONFIGS[name])
    return {"config": name, "seed": seed, **{k: r.get(k) for k in KEYS}}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2, 3, 4])
    ap.add_argument("--configs", nargs="+", default=list(CONFIGS))
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    t0 = time.time()
    jobs = [(c, s) for c in a.configs for s in a.seeds]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(one, jobs))
    print("설정 | 시드 | 이유 | 복귀 시작 | 도착 | 한도 안 | 출발점 거리 | 예상/실제 복귀 | 복귀 거리 | 탐색률 | 확정/인원 (끝까지) | 복귀 시작 때 (일찍 = 생존자 모두 확정인데 실제로 덜 찾음)")
    for r in rows:
        real = (r["t_home"] - r["t_return"]) if r["t_home"] is not None and r["t_return"] is not None else None
        f = lambda v, fmt: fmt.format(v) if v is not None else "-"
        print(f"{r['config']:9s} | {r['seed']} | {r['rth_reason']} | {f(r['t_return'], '{:.0f}')} | {f(r['t_home'], '{:.0f}')} | "
              f"{'O' if r['in_time'] else 'X'} | {r['home_err']:.2f} m | {f(r['eta'], '{:.0f}')}/{f(real, '{:.0f}')} 초 | "
              f"{f(r['return_dist'], '{:.0f}')} m | {r['cov']:.1%} | {f(r["found"], "{}")}/{f(r["people"], "{}")} (거짓 {f(r["false_conf"], "{}")}) | "
              f"복귀 때 {f(r["found_ret"], "{}")}/{f(r["people"], "{}")} (거짓 {f(r["false_ret"], "{}")}){' 일찍' if r['rth_reason'] == 'all_found' and r['found_ret'] is not None and r['found_ret'] < r['people'] else ''}")
    print("\n요약 (설정별): 도착 수, 한도 안 수, 출발점 거리 평균·최대, 실제/예상 복귀 시간 비 평균")
    summary = {}
    for c in a.configs:
        rs = [r for r in rows if r["config"] == c]
        ratio = [(r["t_home"] - r["t_return"]) / r["eta"] for r in rs if r["t_home"] is not None and r["eta"]]
        errs = [r["home_err"] for r in rs if r["home"]]
        summary[c] = {"n": len(rs), "home": sum(bool(r["home"]) for r in rs), "in_time": sum(bool(r["in_time"]) for r in rs),
                      "home_err_mean": float(np.mean(errs)) if errs else None, "home_err_max": float(np.max(errs)) if errs else None,
                      "eta_ratio": float(np.mean(ratio)) if ratio else None,
                      "reasons": {k: sum(r["rth_reason"] == k for r in rs) for k in ("all_found", "time", "explored", None)},
                      "early": sum(r["rth_reason"] == "all_found" and r["found_ret"] is not None and r["found_ret"] < r["people"] for r in rs),
                      "found_ret_mean": float(np.mean([r["found_ret"] for r in rs])) if all(r["found_ret"] is not None for r in rs) else None,
                      "false_ret_sum": sum(r["false_ret"] or 0 for r in rs)}
        s = summary[c]
        print(f"  {c:9s}: 도착 {s['home']}/{s['n']}, 한도 안 {s['in_time']}/{s['n']}, 거리 평균 {s['home_err_mean'] or float('nan'):.2f} m "
              f"최대 {s['home_err_max'] or float('nan'):.2f} m, 실제/예상 {s['eta_ratio'] or float('nan'):.2f}, 이유 {s['reasons']}"
              + (f", 일찍 복귀 {s['early']}/{s['n']}, 복귀 때 찾은 사람 평균 {s['found_ret_mean']:.1f}, 복귀 때 거짓 합 {s['false_ret_sum']}" if s["found_ret_mean"] is not None else ""))
    out = Path("reports") / f"{time.strftime('%Y-%m-%d')}_eval_rth.json"
    out.write_text(json.dumps({"configs": {c: CONFIGS[c] for c in a.configs}, "seeds": a.seeds, "rows": rows, "summary": summary},
                              ensure_ascii=False, indent=1, default=str))
    print(f"\n저장: {out} ({time.time() - t0:.0f}초)")


if __name__ == "__main__":
    main()
