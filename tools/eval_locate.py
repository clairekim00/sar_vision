"""녹화를 재생해 YOLO 탐지 → 지도 좌표 조난자 위치의 오차를 잰다 (Unity 없이, 탐지·메타가 녹화된 run_*.sarlog 필요).

    python tools/eval_locate.py logs/autonomy/run_20261205_205442.sarlog
    python tools/eval_locate.py run.sarlog --locator anchor=center,ground_offset=0.1,min_conf=0.5
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from src.autonomy.mapping import MappingSession                                      # noqa: E402
from src.autonomy.sensors import Dets, FrameMeta, GtGrid, GtPeople, Scan, read_recording   # noqa: E402


def parse_kw(text: str) -> dict:
    kw = {}
    for a in filter(None, text.split(",")):
        k, v = a.split("=")
        kw[k] = v if k == "anchor" else float(v)
    return kw


def replay(path: Path, kw: dict) -> MappingSession:
    s = MappingSession(0.5, locator_kwargs=kw)
    for it in read_recording(path):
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
    return s


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", type=Path)
    ap.add_argument("--locator", default="", help="Locator 파라미터, 예: anchor=center,ground_offset=0.1,min_conf=0.5")
    ap.add_argument("--min-n", type=int, default=40, help="군집으로 인정할 최소 관측 수 (약 2초 이상 일관되게 보임)")
    args = ap.parse_args()
    kw = parse_kw(args.locator)
    for f in args.files:
        s = replay(f, kw)
        loc = s.locator
        print(f"{f.name}: {loc.summary(args.min_n)}")
        r = loc.evaluate(args.min_n)
        if r:
            print("  사람별 가장 가까운 군집까지 거리(m):", {k.replace("Person_", ""): v for k, v in r["per_person"].items()})


if __name__ == "__main__":
    main()
