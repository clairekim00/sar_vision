"""일반 카메라(RGB) vs 열화상(가상) YOLO 탐지율 비교.

Unity 메뉴 SAR > Capture Victim Views (RGB + Thermal) 로 만든
SARBridge/views_thermal/{rgb,thermal}/<조난자>_<거리>m.png 를 같은 모델로 탐지해 자세·거리별 탐지율을 출력한다.
카메라가 조난자 중심을 바라보므로, 화면 중앙을 포함하는 'person' 박스가 있으면 탐지 성공으로 본다.

    python tools/compare_thermal.py [--conf 0.25] [--model yolo11n.pt]
"""
from __future__ import annotations

import argparse
import re
from collections import defaultdict
from pathlib import Path

import cv2

from src.config import Settings
from src.detector import Detector

VIEWS = Path("/mnt/c/sar_vision unity/SARVisionSim/SARBridge/views_thermal")
POSES = ["Standing", "Waving", "Sitting", "Curled", "LyingBack", "LyingFront"]


def hit(det: Detector, img) -> float:
    """화면 중앙을 포함하는 person 박스의 최고 신뢰도 (없으면 0)."""
    h, w = img.shape[:2]
    cx, cy = w / 2, h / 2
    best = 0.0
    for d in det.detect(img):
        mx, my = (d.x2 - d.x1) * 0.15 + 8, (d.y2 - d.y1) * 0.15 + 8
        if d.x1 - mx <= cx <= d.x2 + mx and d.y1 - my <= cy <= d.y2 + my:
            best = max(best, d.conf)
    return best


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--model", default="yolo11n.pt")
    args = ap.parse_args()

    s = Settings.from_env()
    s.conf, s.model = args.conf, args.model
    s.low_light_enhance = False
    s.ignore_rescuers = False
    det = Detector(s)

    # stats[(pose, dist)][mode] = [성공, 전체]
    stats: dict = defaultdict(lambda: {"rgb": [0, 0], "thermal": [0, 0]})
    rows = []
    for f in sorted((VIEWS / "rgb").glob("*.png")):
        m = re.search(r"_(" + "|".join(POSES) + r")((?:_Indoor|_Buried)*)_(\d+)m\.png$", f.name)
        if not m:
            continue
        pose, dist = m.group(1), int(m.group(3))
        rgb = cv2.imread(str(f))
        th = cv2.imread(str(VIEWS / "thermal" / f.name), cv2.IMREAD_GRAYSCALE)   # 열화상은 한 채널
        th = cv2.cvtColor(th, cv2.COLOR_GRAY2BGR)
        a, b = hit(det, rgb), hit(det, th)
        for mode, c in (("rgb", a), ("thermal", b)):
            stats[(pose, dist)][mode][0] += c > 0
            stats[(pose, dist)][mode][1] += 1
        rows.append((f.name, a, b))

    print(f"모델 {args.model}, conf {args.conf}, 이미지 {len(rows)}쌍\n")
    print(f"{'자세':<11}{'거리':>5}   {'RGB':>8}   {'열화상':>8}")
    tot = {"rgb": [0, 0], "thermal": [0, 0]}
    for pose in POSES:
        for dist in (6, 12):
            st = stats.get((pose, dist))
            if not st:
                continue
            r, t = st["rgb"], st["thermal"]
            print(f"{pose:<11}{dist:>4}m   {r[0]:>3}/{r[1]:<4}   {t[0]:>3}/{t[1]:<4}")
            for k in tot:
                tot[k][0] += st[k][0]
                tot[k][1] += st[k][1]
    r, t = tot["rgb"], tot["thermal"]
    print(f"{'합계':<11}{'':>5}   {r[0]:>3}/{r[1]:<4}   {t[0]:>3}/{t[1]:<4}")
    print(f"\n탐지율: RGB {r[0] / max(r[1], 1):.0%}  →  열화상 {t[0] / max(t[1], 1):.0%}")


if __name__ == "__main__":
    main()
