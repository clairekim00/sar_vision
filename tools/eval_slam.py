"""센서 녹화(logs/autonomy/run_*.sarlog) 여러 개를 재생해 위치 추정 오차를 평균 낸다 (Unity 없이).

    python tools/eval_slam.py                       # 스캔 500개 이상인 녹화 전부
    python tools/eval_slam.py logs/autonomy/run_20261203_*.sarlog
    python tools/eval_slam.py --min-scans 1000 --json out.json

주행 하나는 우연에 크게 좌우되므로(스캔 정합 오차가 주행마다 0.3~0.9 m) 알고리즘을 바꿀 때는 이 평균으로 비교한다.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from src.autonomy.mapping import MappingSession          # noqa: E402
from src.autonomy.loop import LoopParams                 # noqa: E402
from src.autonomy.slam import relative                  # noqa: E402
from src.autonomy.sensors import GtGrid, Scan, read_recording   # noqa: E402
from src.config import AUTONOMY_DIR                       # noqa: E402


def replay(path: Path, loop: bool = True, matcher_kwargs: dict | None = None) -> dict | None:
    # --no-loop: 키프레임은 만들지만 루프 감지만 끔 (키프레임 오차를 같은 조건으로 비교하기 위해)
    s = MappingSession(cell=0.5, loop=True, loop_params=None if loop else LoopParams(min_score=9.0),
                       matcher_kwargs=matcher_kwargs)
    first_offset = None
    for item in read_recording(path):
        if isinstance(item, GtGrid):
            s.on_gt_grid(item)
        elif isinstance(item, Scan):
            if first_offset is None:      # 파이썬이 Play 시작보다 늦게 붙으면 주행 기록 기준과 정답이 처음부터 어긋남
                first_offset = float(np.hypot(*(item.odom[:2] - item.gt[:2])))
            s.on_scan(item)
    if s.scans == 0:
        return None
    out = {"file": path.name, "scans": s.scans, "dist_m": round(s.distance, 1), "start_offset_m": round(first_offset, 2)}
    for k in ("odom", "slam"):
        now, mean, mx = s.error_stats(k)
        out[k] = {"final": round(now, 2), "mean": round(mean, 2), "max": round(mx, 2)}
    sc = s.scores().get("slam")
    if sc is not None:
        out["slam"]["occ_precision"] = round(sc.occ_precision, 3)
        out["slam"]["occ_recall"] = round(sc.occ_recall, 3)
    out["matched"], out["skipped"] = s.matcher.stats["matched"], s.matcher.stats["skipped"]
    ke = s.keyframe_error()
    if ke:
        out["kf_mean"], out["kf_max"] = round(ke[0], 2), round(ke[1], 2)
    if s.closer is not None:
        out["loops"] = len(s.closer.loops)
        out["loop_tries"] = s.closer.stats["tries"]
        errs = []                                    # 루프 엣지가 실제로 맞았는지 (정답과 비교, 최적화 전 측정값)
        for e in s.closer.edges:
            if e.loop:
                gt_rel = relative(s.closer.kfs[e.i].scan.gt, s.closer.kfs[e.j].scan.gt)
                d = e.z - gt_rel
                errs.append(round(float(np.hypot(d[0], d[1])), 2))
        out["loop_edge_err"] = errs
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*", type=Path, help="녹화 파일 (기본: logs/autonomy/run_*.sarlog 전부)")
    ap.add_argument("--min-scans", type=int, default=500, help="이보다 짧은 녹화는 건너뜀 (기본 500)")
    ap.add_argument("--max-start-offset", type=float, default=float("inf"), help="시작 때 주행 기록과 정답이 이보다 어긋난 녹화는 건너뜀 (기본: 안 건너뜀 — 지도 기준을 첫 정답 위치에 맞춤)")
    ap.add_argument("--no-loop", action="store_true", help="루프 클로저 끄기 (비교 기준)")
    ap.add_argument("--matcher", default="", help="스캔 정합 파라미터 덮어쓰기, 예: search_xy=0.15,min_gain=0.02")
    ap.add_argument("--json", type=Path, help="결과를 JSON으로 저장")
    args = ap.parse_args()

    kw = {k: float(v) for k, v in (a.split('=') for a in args.matcher.split(',') if a)}
    if 'search_th_deg' in kw:
        kw['search_th'] = np.radians(kw.pop('search_th_deg'))
    files = args.files or sorted(AUTONOMY_DIR.glob("run_*.sarlog"))
    rows = []
    for f in files:
        t0 = time.perf_counter()
        r = replay(f, loop=not args.no_loop, matcher_kwargs=kw)
        if r is None or r["scans"] < args.min_scans:
            print(f"건너뜀 {f.name} ({0 if r is None else r['scans']} 스캔)", flush=True)
            continue
        r["seconds"] = round(time.perf_counter() - t0, 1)
        if r["start_offset_m"] > args.max_start_offset:
            print(f"건너뜀 {f.name}: 시작 때 주행 기록과 정답이 {r['start_offset_m']} m 어긋남 (Play 후 늦게 접속한 녹화 — 오차 비교 불가)")
            continue
        rows.append(r)
        print(f"{r['file']}  스캔 {r['scans']:5d}  주행 {r['dist_m']:6.0f} m | "
              f"odom 평균 {r['odom']['mean']:5.2f} 최대 {r['odom']['max']:5.2f} | "
              f"slam 평균 {r['slam']['mean']:5.2f} 최대 {r['slam']['max']:5.2f} 마지막 {r['slam']['final']:5.2f}"
              f"  정밀도 {r['slam'].get('occ_precision', 0):.1%}  ({r['seconds']}초)", flush=True)
        if "kf_mean" in r:
            print(f"    키프레임 오차 평균 {r['kf_mean']:.2f} 최대 {r['kf_max']:.2f}"
                  + (f" | 루프 {r['loops']}개 (시도 {r['loop_tries']}), 루프 엣지 실제 오차 {r['loop_edge_err']}" if "loops" in r else ""), flush=True)

    if not rows:
        raise SystemExit("평가할 녹화가 없습니다")
    mean = np.mean([r["slam"]["mean"] for r in rows])
    mx = np.mean([r["slam"]["max"] for r in rows])
    fin = np.mean([r["slam"]["final"] for r in rows])
    worst = max(r["slam"]["max"] for r in rows)
    if all("kf_mean" in r for r in rows):
        print(f"\n키프레임 위치 오차 (루프 {'끔' if args.no_loop else '켬'}): 평균 {np.mean([r['kf_mean'] for r in rows]):.2f} m / "
              f"최대 평균 {np.mean([r['kf_max'] for r in rows]):.2f} m / 가장 나쁜 최대 {max(r['kf_max'] for r in rows):.2f} m / "
              f"장애물 정밀도 평균 {np.mean([r['slam'].get('occ_precision', 0) for r in rows]):.1%}")
    print(f"\n녹화 {len(rows)}개 평균: slam 위치 오차 평균 {mean:.2f} m / 최대 평균 {mx:.2f} m / 마지막 평균 {fin:.2f} m "
          f"(가장 나쁜 최대 {worst:.2f} m)")
    if args.json:
        args.json.write_text(json.dumps(rows, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
