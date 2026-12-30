"""Unity 없이 2D 시뮬레이터(sim2d)에서 여러 시드·설정을 병렬로 돌려 평균과 편차를 낸다 (재현 가능한 평가).

    python tools/eval_sim2d.py                          # 시드 0~7, 설정 3가지 (dwa+루프 클로저 / dwa / pp)
    python tools/eval_sim2d.py --seeds 0 1 2 --seconds 600 --json out.json
    python tools/eval_sim2d.py --configs low-lidar low-depth clean-depth dwa+loop   # 낮은 잔해: 라이다만 vs 깊이 카메라

시드는 기둥·잔해 25개의 배치와 움직이는 물체의 위상을 바꾼다 (방 구조는 같음).
"""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

CONFIGS = {
    "dwa+loop": dict(local="dwa", loop=True),
    "dwa": dict(local="dwa", loop=False),
    "pp": dict(local="pp", loop=False),
    # 낮은 잔해 40개(차체를 막는 것 27개, 라이다에 안 보임): 라이다만 vs 깊이 카메라 추가. clean-depth = 잔해 없는 세계에서 깊이 카메라가 해치지 않는지
    "low-lidar": dict(local="dwa", loop=True, low=40, depth=False),
    "low-depth": dict(local="dwa", loop=True, low=40, depth=True),
    "clean-depth": dict(local="dwa", loop=True, low=0, depth=True),
    # 임무 지표: 조난자 8명 + 거짓 탐지 잔해 8개 (카메라 탐지 모델은 Unity 녹화에서 맞춤). 주행은 dwa+loop와 같고, check만 의심 탐지를 다가가 확인
    "people": dict(local="dwa", loop=True, people=True, check=False),
    "people+check": dict(local="dwa", loop=True, people=True, check=True),
    # 충돌 예측·후방 카메라 (물체 접촉 수로 비교). lowobj = 움직이는 물체 절반이 라이다보다 낮음
    "verify+guard": dict(local="dwa", loop=True, people=True, check=True, verify=True, guard=True),
    "lowobj": dict(local="dwa", loop=True, people=True, check=True, verify=True, low_agents=True),
    "lowobj+guard": dict(local="dwa", loop=True, people=True, check=True, verify=True, low_agents=True, guard=True),
    "lowobj+rear": dict(local="dwa", loop=True, people=True, check=True, verify=True, low_agents=True, guard=True, rear=True),
    "people+verify": dict(local="dwa", loop=True, people=True, check=True, verify=True),
}


def job(args):
    name, seed, seconds = args
    from src.autonomy import sim2d
    from src.config import setup_logging
    setup_logging("WARNING")
    out = Path(tempfile.gettempdir()) / f"sim2d_{name}_{seed}.png"
    t0 = time.perf_counter()
    r = sim2d.run(seconds, seed, out=out, quiet=True, **CONFIGS[name])
    r["config"], r["wall"] = name, time.perf_counter() - t0
    return {k: (v if isinstance(v, (int, float, str, bool)) else float(v)) for k, v in r.items()}


def done(r) -> bool:
    """탐색 완료 = 끝났고, 남은 경계가 블랙리스트라서 끝난 것(막힘)이 아님 (2026-12-06부터 구분)."""
    return bool(r["finished"]) and not r.get("end_blocked", 0)


def end_label(r) -> str:
    return "완료" if done(r) else ("막힘" if r["finished"] else "시간 끝")


def ms(vals, fmt="{:.1f}"):
    v = np.array(vals, float)
    v = v[~np.isnan(v)]
    return "-" if not len(v) else (fmt + " ± " + fmt).format(v.mean(), v.std())


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, nargs="+", default=list(range(8)))
    ap.add_argument("--seconds", type=float, default=900.0, help="시뮬레이션 시간 제한 (초)")
    ap.add_argument("--configs", nargs="+", default=list(CONFIGS), choices=list(CONFIGS))
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()

    jobs = [(c, s, args.seconds) for s in args.seeds for c in args.configs]
    t0 = time.perf_counter()
    rows = []
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        for r in ex.map(job, jobs):
            rows.append(r)
            print(f"{r['config']:9s} seed {r['seed']}: {end_label(r)} {r['t']:.0f}초 탐색률 {r['cov']:.1%} "
                  f"부딪힘 {r.get('bumps', '-')} 위치 오차 {r['slam_err']:.2f} m ({r['wall']:.0f}초)", flush=True)

    print(f"\n시드 {len(args.seeds)}개 × 설정 {len(args.configs)}개, 시간 제한 {args.seconds:.0f}초 (평균 ± 표준편차), 전체 {time.perf_counter() - t0:.0f}초")
    print("('완료' = 남은 경계 없음. 실패로 포기한 경계만 남아 멈춘 것은 '막힘'으로 따로 셈)")
    print("| 설정 | 완료한 시드 | 막힘으로 끝 | 완료 시간(초, 완료한 것만) | 탐색률 | 위치 오차 평균(m) | 부딪힘 | 목표 포기 | 물체 접촉 |")
    print("|---|---|---|---|---|---|---|---|---|")
    for c in args.configs:
        rs = [r for r in rows if r["config"] == c]
        ok = [r for r in rs if done(r)]
        blocked = sum(bool(r["finished"]) and not done(r) for r in rs)
        print(f"| {c} | {len(ok)}/{len(rs)} | {blocked} | {ms([r['t'] for r in ok], '{:.0f}')} | {ms([100 * r['cov'] for r in rs])}% | "
              f"{ms([r['slam_err'] for r in rs], '{:.2f}')} | {ms([r.get('bumps', 0) for r in rs])} | {ms([r.get('blacklisted', 0) for r in rs])} | "
              f"{ms([r.get('contacts', 0) for r in rs])} |")
    low_rows = [r for r in rows if r["config"].startswith("low-")]
    if low_rows:
        print("\n낮은 잔해 (걸림 = 차체가 낮은 잔해에 걸린 횟수, 재현율·정밀도 = 깊이 카메라 낮은 장애물 지도 vs 정답)")
        print("| 설정 | 걸림 | 걸림이 있었던 시드 | 막힌 이동(스텝) | 완료한 시드 | 완료 시간(초) | 탐색률 | 재현율 | 정밀도 |")
        print("|---|---|---|---|---|---|---|---|---|")
        for c in args.configs:
            rs = [r for r in low_rows if r["config"] == c]
            if not rs:
                continue
            ok = [r for r in rs if done(r)]
            print(f"| {c} | {ms([r['low_contacts'] for r in rs])} | {sum(r['low_contacts'] > 0 for r in rs)}/{len(rs)} | "
                  f"{ms([r['collisions'] for r in rs], '{:.0f}')} | {len(ok)}/{len(rs)} | {ms([r['t'] for r in ok], '{:.0f}')} | "
                  f"{ms([100 * r['cov'] for r in rs])}% | {ms([100 * r.get('low_recall', float('nan')) for r in rs], '{:.0f}')}% | "
                  f"{ms([100 * r.get('low_precision', float('nan')) for r in rs], '{:.0f}')}% |")
    ppl = [r for r in rows if "found" in r]
    if ppl:
        print("\n임무 지표 (조난자 8명: 찾음 = 관측 40번으로 확정된 위치가 정답 3 m 안, 평균 발견 시간은 못 찾으면 시간 제한으로 침)")
        print("| 설정 | 찾은 사람 | 600초 안 | 평균 발견 시간(초) | 마지막 발견(초) | 거짓 확정 | 확인 (사람 판정/기준 올림/전체) | 끝난 시간(초) | 탐색률 |")
        print("|---|---|---|---|---|---|---|---|---|")
        for c in args.configs:
            rs = [r for r in ppl if r["config"] == c]
            if not rs:
                continue
            print(f"| {c} | {ms([r['found'] for r in rs])} | {ms([r['found_600'] for r in rs])} | {ms([r['mean_find'] for r in rs], '{:.0f}')} | "
                  f"{ms([r['last_find'] for r in rs], '{:.0f}')} | {ms([r['false_conf'] for r in rs])} | "
                  f"{sum(r.get('check_confirmed', 0) for r in rs)}/{sum(r.get('check_rejected', 0) for r in rs)}/{sum(r.get('checks', 0) for r in rs)} | {ms([r['t'] for r in rs], '{:.0f}')} | "
                  f"{ms([100 * r['cov'] for r in rs])}% |")
    if args.json:
        args.json.write_text(json.dumps(rows, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
