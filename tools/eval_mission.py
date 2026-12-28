"""임무 지표: 생존자를 '언제' 몇 명 찾았나 (녹화 재생, Unity 없이).

탐색률(라이다 지도를 얼마나 채웠나)은 수색의 목적이 아니다. 이 도구는 녹화를 재생해
정답 없이 만든 생존자 위치(Locator, 관측 40번이면 확정)가 정답 3 m 안에 처음 들어온 시각을 사람마다 재고,
같은 시각의 탐색률과 나란히 보여 준다. 정답 위치는 채점에만 쓴다.

    python tools/eval_mission.py logs/autonomy/run_20261206_165320.sarlog
    python tools/eval_mission.py a.sarlog b.sarlog --json reports/mission.json

지표
  - 찾은 사람 / 전체, 거짓 확정 수
  - 사람별 발견 시각 (주행 시작 기준 초)
  - 평균 발견 시간: 정해진 시간(--horizon, 기본 600초) 안에 못 찾은 사람은 그 시간으로 침. 작을수록 좋음.
    주행이 그보다 짧으면 비교할 수 없어 표시만 함
  - 마지막 발견 시각과 탐색률 95% 도달 시각: 마지막 사람을 찾은 뒤에도 오래 돌았는지
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from src.autonomy.mapping import MappingSession                                              # noqa: E402
from src.autonomy.sensors import Dets, FrameMeta, GtGrid, GtPeople, Scan, read_recording    # noqa: E402

CHECKPOINTS = (60, 120, 180, 300, 450, 600, 900)


def load_gt_grid(path: Path) -> GtGrid | None:
    for it in read_recording(path):
        if isinstance(it, GtGrid):
            return it
    return None


def replay(path: Path, gt_grid: GtGrid | None = None, ekf: bool = True, dyn_cell: float = 0.0, gyro_tail: bool = False, start_still: bool = False, field_every: int = 10, move_win: float = 0.0) -> tuple[MappingSession, float, float, np.ndarray]:
    # ekf: 녹화에 IMU가 있으면 실주행처럼 EKF 예측을 스캔 정합에 씀 (IMU 없는 녹화에선 효과 없음).
    # 슬립 켠 녹화를 EKF 없이 재생하면 정합이 지도 밖으로 벗어나 멈춤 (2026-12-08 run_20261207_235022)
    s = MappingSession(0.5, ekf=ekf, matcher_kwargs={"dyn_cell": dyn_cell, "field_every": field_every, "move_win": move_win}, gyro_tail=gyro_tail, start_still=start_still)
    err = []                                 # (시각, 스캔 정합 위치 오차 m) — 스캔마다
    t0 = t1 = None
    for it in read_recording(path):
        if gt_grid is not None and s.gt_grid is None and not isinstance(it, GtGrid):
            s.on_gt_grid(gt_grid)            # 정답 격자가 빠진 녹화 (12-06 node.py 녹화 순서 버그): 같은 장면의 다른 녹화에서 빌림
        if isinstance(it, GtGrid):
            s.on_gt_grid(it)
        elif isinstance(it, FrameMeta):
            s.on_meta(it)
        elif isinstance(it, Dets):
            s.on_dets(it)
        elif isinstance(it, GtPeople):
            s.on_gt_people(it)
        elif isinstance(it, Scan):
            s.on_scan(it)
            t0 = it.t if t0 is None else t0
            t1 = it.t
            if not s.scans:
                continue                     # start_still: 아직 지도 시작 전
            err.append((it.t - t0, float(np.hypot(*(s.pose["slam"][:2] - it.gt[:2])))))
    return s, t0 or 0.0, t1 or 0.0, np.array(err).reshape(-1, 2)


def coverage_at(timeline: list, t: float) -> float | None:
    vals = [c for tt, _, c in timeline if tt <= t]
    return vals[-1] if vals else None


def first_time(timeline: list, level: float, t0: float) -> float | None:
    for tt, _, c in timeline:
        if c >= level:
            return tt - t0
    return None


def evaluate(path: Path, min_n: int, gt_grid: GtGrid | None = None, horizon: float = 600.0, home_after: float = 300.0, dyn_cell: float = 0.0, gyro_tail: bool = False, start_still: bool = False, field_every: int = 10, move_win: float = 0.0) -> dict | None:
    s, t0, t1, err = replay(path, gt_grid, dyn_cell=dyn_cell, gyro_tail=gyro_tail, start_still=start_still, field_every=field_every, move_win=move_win)
    r = s.locator.evaluate(min_n)
    if r is None:
        return None
    dur = t1 - t0
    found = {k: (None if v is None else round(v - t0, 1)) for k, v in r["found_t"].items()}
    times = sorted(v for v in found.values() if v is not None)
    mean_t = float(np.mean([min(v, horizon) if v is not None else horizon for v in found.values()])) if found and dur >= horizon else None
    home = None; best = (None, None)          # 정답 위치로 잰 출발점(첫 스캔 정답 위치) 최소 거리, home_after초 뒤 (출발 직후 제외)
    for it in read_recording(path):
        if isinstance(it, Scan):
            home = it.gt[:2] if home is None else home
            if it.t - t0 >= home_after:
                d = float(np.hypot(*(it.gt[:2] - home)))
                if best[0] is None or d < best[0]:
                    best = (d, it.t - t0)
    curve = []
    for c in CHECKPOINTS:
        if c > dur + 1:
            break
        cov = coverage_at(s.timeline, t0 + c)
        curve.append({"t": c, "found": sum(v <= c for v in times), "coverage": None if cov is None else round(cov, 3)})
    off = err[err[:, 1] > 3.0, 0]             # 위치 오차가 3 m를 넘은 시각들
    return {
        "file": path.name, "duration": round(dur, 1), "people": r["people"], "found": len(times),
        "false": len(r["false_t"]), "false_t": [round(t - t0, 1) for t in r["false_t"]],
        "found_t": found, "horizon": horizon, "found_by_horizon": sum(v <= horizon for v in times), "mean_find_time": None if mean_t is None else round(mean_t, 1),
        "last_find": times[-1] if times else None,
        "coverage_95": first_time(s.timeline, 0.95, t0), "coverage_end": round(s.timeline[-1][2], 3) if s.timeline else None,
        "curve": curve,
        "home_gt_min": None if best[0] is None else round(best[0], 2), "home_gt_min_t": None if best[1] is None else round(best[1], 1),
        "slam_err_mean": round(float(err[:, 1].mean()), 3), "slam_err_max": round(float(err[:, 1].max()), 2),
        "slam_3m_t": round(float(off[0]), 1) if len(off) else None,
    }


def show(r: dict) -> None:
    print(f"{r['file']}: 주행 {r['duration']:.0f}초, 정답 {r['people']}명 중 {r['found']}명 찾음, 거짓 확정 {r['false']}개")
    if r.get("home_gt_min") is not None:
        print(f"  출발점까지 실제 최소 거리 (300초 뒤, 정답 위치) {r['home_gt_min']:.2f} m ({r['home_gt_min_t']:.0f}초)")
    print(f"  위치 오차 (스캔 정합) 평균 {r['slam_err_mean']:.2f} m, 최대 {r['slam_err_max']:.2f} m, 3 m 넘은 시각 {'없음' if r['slam_3m_t'] is None else str(r['slam_3m_t']) + '초'}")
    for name, t in sorted(r["found_t"].items(), key=lambda kv: (kv[1] is None, kv[1] or 0)):
        print(f"  {name.replace('Person_', ''):<22} {'못 찾음' if t is None else f'{t:6.1f}초'}")
    h = r["horizon"]
    mt = f"{r['mean_find_time']}초" if r["mean_find_time"] is not None else f"- (주행이 {h:.0f}초보다 짧음)"
    print(f"  {h:.0f}초 안에 {r['found_by_horizon']}명, 평균 발견 시간 {mt} (못 찾은 사람 = {h:.0f}초), 마지막 발견 {r['last_find']}초, "
          f"탐색률 95% 도달 {'-' if r['coverage_95'] is None else round(r['coverage_95'])}초, "
          f"끝 탐색률 {'-' if r['coverage_end'] is None else format(r['coverage_end'], '.1%')}")
    print("  시간(초) | 찾은 사람 | 탐색률")
    for c in r["curve"]:
        cov = "-" if c["coverage"] is None else f"{c['coverage']:.1%}"
        print(f"  {c['t']:>8} | {c['found']:>9} | {cov}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", type=Path)
    ap.add_argument("--min-n", type=int, default=40, help="군집 확정 최소 관측 수 (eval_locate와 같음)")
    ap.add_argument("--json", type=Path, help="결과를 JSON으로 저장")
    ap.add_argument("--horizon", type=float, default=600.0, help="평균 발견 시간의 기준 시간 (초)")
    ap.add_argument("--gt-grid-from", type=Path, help="정답 격자가 없는 녹화용: 같은 장면의 이 녹화에서 정답 격자를 가져옴 (탐색률 계산에만 씀)")
    ap.add_argument("--dyn-cell", type=float, default=0.0, help="움직이는 점 빼기 (실주행의 SAR_DYN_CELL과 같은 값으로 재생해야 실주행과 맞음)")
    ap.add_argument("--field-every", type=int, default=10, help="정합 점수판을 스캔 몇 번마다 다시 만들지 (실주행의 SAR_FIELD_EVERY와 같게)")
    ap.add_argument("--move-win", type=float, default=0.0, help="움직이는 물체의 점만 빼기 (실주행의 SAR_MOVE_WIN과 같게)")
    ap.add_argument("--gyro-tail", action="store_true", help="빠진 자이로 조각 채우기 (실주행의 SAR_GYRO_TAIL과 같게)")
    ap.add_argument("--start-still", action="store_true", help="도는 중이면 지도 시작을 미룸 (실주행의 SAR_START_STILL과 같게)")
    args = ap.parse_args()
    gt = load_gt_grid(args.gt_grid_from) if args.gt_grid_from else None
    out = []
    for f in args.files:
        r = evaluate(f, args.min_n, gt, args.horizon, dyn_cell=args.dyn_cell, gyro_tail=args.gyro_tail, start_still=args.start_still, field_every=args.field_every, move_win=args.move_win)
        if r is None:
            print(f"{f.name}: 정답 조난자 위치(gt_people)가 없는 녹화라 건너뜀")
            continue
        show(r)
        out.append(r)
    if args.json:
        args.json.write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
