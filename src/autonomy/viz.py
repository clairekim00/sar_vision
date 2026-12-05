"""지도·궤적 그림 (PNG).

배경: 미관측 = 회색, 빈 칸 = 흰색, 장애물 = 검정 (정답 장애물은 옅은 빨강으로 겹쳐 표시)
궤적: 정답 = 초록, 지도를 만들 때 쓴 위치(주행 기록 또는 추정) = 파랑
마지막 스캔 끝점 = 주황 점, 깊이 카메라가 본 낮은 장애물 = 황갈색 사각형
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from .grid import FREE, OCC, OccupancyGrid
from .sensors import GtGrid, Scan


def render(grid: OccupancyGrid, gt: GtGrid | None = None, traj_gt: list | None = None, traj_used: list | None = None,
           last: tuple[Scan, np.ndarray] | None = None, scale: int | None = None, title: str = "",
           plan=None, low: np.ndarray | None = None, low_cell: float = 0.25) -> np.ndarray:
    scale = scale or max(2, min(6, 720 // max(grid.w, grid.h)))     # 그림 한 변이 약 720 px
    cls = grid.classify()
    img = np.full((grid.h, grid.w, 3), 150, np.uint8)
    img[cls == FREE] = (245, 245, 245)
    img[cls == OCC] = (20, 20, 20)

    if gt is not None:
        # 정답 장애물을 지도 칸에 옮겨 옅은 빨강으로 (관측 안 된 곳만 — 비교용)
        h, w = gt.occ.shape
        ys, xs = np.nonzero(gt.occ)
        pts = np.stack([gt.origin[0] + (xs + 0.5) * gt.cell, gt.origin[1] + (ys + 0.5) * gt.cell], axis=-1)
        c = grid.to_cell(pts)
        ok = grid.in_bounds(c)
        c = c[ok]
        sel = cls[c[:, 1], c[:, 0]] != OCC
        img[c[sel, 1], c[sel, 0]] = (170, 170, 225)

    img = cv2.resize(img, (grid.w * scale, grid.h * scale), interpolation=cv2.INTER_NEAREST)

    def px(xy) -> tuple[int, int]:
        c = (np.asarray(xy[:2]) - grid.origin) / grid.cell * scale
        return int(c[0]), int(c[1])

    for traj, color in ((traj_gt, (60, 170, 60)), (traj_used, (200, 90, 30))):
        if traj and len(traj) > 1:
            pts = np.array([px(p) for p in traj], np.int32)
            cv2.polylines(img, [pts], False, color, 2, cv2.LINE_AA)

    if low is not None and len(low):               # 깊이 카메라가 본 낮은 장애물 (라이다에 안 보이는 것): 황갈색 사각형
        half = max(1, int(low_cell / grid.cell * scale / 2))
        for q in low:
            x, y = px(q)
            cv2.rectangle(img, (x - half, y - half), (x + half, y + half), (0, 150, 220), -1)

    explorer = plan if hasattr(plan, "planner") else None     # Explorer를 받으면 계획 + 트랙 + DWA 궤적
    if explorer is not None:
        plan = explorer.plan
    if plan is not None:                        # 경계 탐색 계획: 후보 경계(하늘색), 경로(보라), 목표(빨강)
        for f in getattr(plan, "frontiers", [])[:30]:
            cv2.circle(img, px(f.xy), 3, (230, 200, 60), -1)
        path = getattr(plan, "path", [])
        if len(path) > 1:
            cv2.polylines(img, [np.array([px(p) for p in path], np.int32)], False, (180, 40, 200), 2, cv2.LINE_AA)
        if getattr(plan, "goal", None) is not None:
            cv2.drawMarker(img, px(plan.goal.xy), (0, 0, 230), cv2.MARKER_CROSS, 14, 3)

    if explorer is not None:
        tr = getattr(explorer, "tracker", None)
        if tr is not None:                      # 움직이는 물체: 후보 점(분홍), 트랙 원 + 1초 뒤 예측 화살표(자홍)
            for q in tr.last_points:
                cv2.circle(img, px(q), 1, (180, 120, 255), -1)
            for t in tr.confirmed():
                cv2.circle(img, px(t.pos), max(3, int(t.radius / grid.cell * scale)), (200, 0, 200), 2)
                if t.speed > 0.1:
                    cv2.arrowedLine(img, px(t.pos), px(t.predict(1.0)), (200, 0, 200), 2, tipLength=0.3)
        bt = getattr(explorer.follower, "best_traj", None)
        if bt is not None and len(bt) > 1:     # DWA가 고른 궤적 (초록, 양보 후진이면 빨강)
            col = (0, 0, 255) if getattr(explorer.follower, "yielding", False) else (0, 200, 0)
            cv2.polylines(img, [np.array([px(p) for p in bt], np.int32)], False, col, 2, cv2.LINE_AA)

    if last is not None:
        scan, pose = last
        hit = scan.ranges > 0
        a = pose[2] + scan.angles[hit]
        ex = pose[0] + np.cos(a) * scan.ranges[hit]
        ey = pose[1] + np.sin(a) * scan.ranges[hit]
        for x, y in zip(ex, ey):
            cv2.circle(img, px((x, y)), 1, (0, 140, 255), -1)
        p = px(pose)
        cv2.circle(img, p, 5, (200, 90, 30), -1)
        q = (int(p[0] + 12 * np.cos(pose[2])), int(p[1] + 12 * np.sin(pose[2])))
        cv2.line(img, p, q, (200, 90, 30), 2)

    img = cv2.flip(img, 0)          # 지도 y(=Unity z)가 위로 가게
    if title:                                   # 여러 줄 (| 로 구분), 그림 위에 흰 띠로 붙임
        lines = [t.strip() for t in title.split("|")]
        band = np.full((18 * len(lines) + 6, img.shape[1], 3), 255, np.uint8)
        for i, t in enumerate(lines):
            cv2.putText(band, t, (6, 16 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
        img = np.concatenate([band, img], axis=0)
    return img


def save(path: Path, img: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp.png")
    cv2.imwrite(str(tmp), img)
    tmp.replace(path)               # 보는 쪽에서 반쯤 쓴 파일을 읽지 않게
