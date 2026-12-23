"""Unity 연속 실주행(tools/unity_batch.sh) 결과를 회차별 표 + 평균·편차로 묶는다 (Notion 4번 정량 검증용 마크다운).

    python tools/unity_batch_table.py .bg/unity_batch_<시각> reports/<날짜>_unity_batch.json

회차 로그(runN.log)에서 복귀 이유·복귀 시간·출발점 거리·주차를, eval_mission JSON에서 발견 인원·거짓 확정·탐색률을 가져와
녹화 파일 이름으로 맞춘다.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import numpy as np

PAT = {
    "rec": re.compile(r"센서 녹화: .*/(run_\S+\.sarlog)"),
    "rth": re.compile(r"출발점 복귀 시작 \((.+?)\): 경과 (\d+)초, 예상 복귀 (\S+)초"),
    "home": re.compile(r"출발점 (.+?): 복귀 (\d+)초 \(전체 (\d+)초\), 남은 거리 ([\d.]+) m"),
    "park": re.compile(r"주차 끝: ([^,\s]+)"),
}


def parse_log(text: str) -> dict:
    r = {"rec": None, "reason": None, "t_return": None, "eta": None, "home_how": None, "t_back": None, "t_total": None, "home_err": None, "park": None}
    for line in text.splitlines():
        if m := PAT["rec"].search(line):
            r = {**dict.fromkeys(r), "rec": m[1]}          # 새 Play = 새 녹화 → 앞 기록 버림
        elif m := PAT["rth"].search(line):
            r.update(reason=m[1], t_return=int(m[2]), eta=None if m[3] == "-" else int(m[3]))
        elif m := PAT["home"].search(line):
            r.update(home_how=m[1], t_back=int(m[2]), t_total=int(m[3]), home_err=float(m[4]))
        elif m := PAT["park"].search(line):
            r["park"] = m[1]
    return r


def ms(xs, d: int = 1) -> str:
    xs = [x for x in xs if x is not None]
    return f"{np.mean(xs):.{d}f} ± {np.std(xs):.{d}f}" if xs else "-"


def main() -> None:
    batch, mjson = Path(sys.argv[1]), Path(sys.argv[2])
    mission = {m["file"]: m for m in json.loads(mjson.read_text())}
    runs = []
    for log in sorted(batch.glob("run*.log"), key=lambda p: int(p.stem[3:])):
        r = parse_log(log.read_text(errors="replace"))
        r["run"] = int(log.stem[3:])
        r["m"] = mission.get(r["rec"])
        runs.append(r)
    runs = [r for r in runs if r["rec"]]          # Play가 안 된 회차(녹화 없음)는 표에서도 뺌
    f = lambda v, fmt="{}": "-" if v is None else fmt.format(v)
    print("| 회 | 복귀 이유 | 복귀 시작 | 도착 | 복귀 시간 (예상) | 출발점 거리 | 주차 | 600초 안 발견 | 거짓 군집 (재생) | 끝 탐색률 | 전체 |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for r in runs:
        m = r["m"] or {}
        print(f"| {r['run']} | {f(r['reason'])} | {f(r['t_return'], '{}초')} | {f(r['home_how'])} | {f(r['t_back'], '{}초')} ({f(r['eta'], '{}초')}) | "
              f"{f(r['home_err'], '{:.2f} m')} | {f(r['park'])} | {f(m.get('found_by_horizon'))}/{f(m.get('people'))} | {f(m.get('false'))} | "
              f"{f(m.get('coverage_end'), '{:.1%}')} | {f(r['t_total'], '{}초')} |")
    ok = [r for r in runs if r["home_how"]]
    ms_ = [r["m"] for r in runs if r["m"]]
    reasons = {k: sum(r["reason"] == k for r in runs) for k in ("생존자 모두 확정", "시간 한도", "탐색 끝")}
    print(f"\n- 출발점 도착 {len(ok)}/{len(runs)}, 복귀 이유 " + " · ".join(f"{k} {v}" for k, v in reasons.items()))
    print(f"- 600초 안 발견 {ms([m['found_by_horizon'] for m in ms_])} / 8 (최소 {min((m['found_by_horizon'] for m in ms_), default='-')}, "
          f"최대 {max((m['found_by_horizon'] for m in ms_), default='-')}), 거짓 군집 합 (녹화 재생, 판정 미반영) {sum(m['false'] for m in ms_)}")
    print(f"- 출발점 거리 {ms([r['home_err'] for r in ok], 2)} m, 복귀 시간 {ms([r['t_back'] for r in ok])}초, 전체 {ms([r['t_total'] for r in ok])}초, "
          f"끝 탐색률 {ms([100 * m['coverage_end'] for m in ms_ if m.get('coverage_end') is not None])} %")


if __name__ == "__main__":
    main()
