"""지도 만들기 세션: 같은 라이다 스캔으로 세 장의 지도를 동시에 만들어 위치 추정 방법을 비교한다.

    - "gt"   : 정답 위치로 쌓은 지도 — 지도 쌓기 자체의 기준 (위치 오차 0일 때의 최선)
    - "odom" : 주행 기록 위치 — 위치 추정 없이 쌓으면 오차가 쌓여 벽이 번지고 겹침
    - "slam" : 스캔 정합으로 보정한 위치 (slam.py) — 정답은 쓰지 않음

실시간(node.py)과 녹화 재생(python main.py map --replay)이 같은 코드를 쓴다.
"""

from __future__ import annotations

import logging

import numpy as np

from . import viz
from .grid import OccupancyGrid
from .metrics import MapScore, coverage, pose_error, score_map
from .sensors import GtGrid, Scan
from .slam import ScanMatcher

log = logging.getLogger("sar_vision.autonomy")

DEFAULT_AREA = ((-105.0, -105.0), (105.0, 105.0))
LABELS = {"gt": "ground truth", "odom": "odometry", "slam": "scan matching"}


class MappingSession:
    POSES = ("gt", "odom", "slam")

    def __init__(self, cell: float = 0.5, slam: bool = True):
        self.cell = cell
        self.poses_used = self.POSES if slam else ("gt", "odom")
        self.gt_grid: GtGrid | None = None
        self.maps: dict[str, OccupancyGrid] = {}
        self.matcher: ScanMatcher | None = None
        self.traj: dict[str, list[np.ndarray]] = {k: [] for k in self.poses_used}
        self.pose: dict[str, np.ndarray] = {}
        # 주행 거리별 위치 오차: {"odom": [(거리 m, 오차 m, 방향 오차 도)], "slam": [...]}
        self.err: dict[str, list[tuple[float, float, float]]] = {k: [] for k in self.poses_used if k != "gt"}
        self.distance = 0.0
        self.last: Scan | None = None
        self.scans = 0
        self.overlay = None                                     # 경계 탐색 운전자 (explore.Explorer) — 스캔 정합 지도에 계획·트랙을 그림
        self.timeline: list[tuple[float, float, float]] = []   # (Unity 시각 s, 주행 m, 탐색률) 10초마다

    # ── 입력 ──
    def on_gt_grid(self, g: GtGrid) -> None:
        self.gt_grid = g
        if not self.maps:
            h, w = g.occ.shape
            self._make_maps(tuple(g.origin), (w * g.cell, h * g.cell))
        log.info("정답 격자 수신: %dx%d (%.2f m), 장애물 칸 %d", g.occ.shape[1], g.occ.shape[0], g.cell, int(g.occ.sum()))

    def on_scan(self, s: Scan) -> None:
        if not self.maps:
            (x0, y0), (x1, y1) = DEFAULT_AREA
            self._make_maps((x0, y0), (x1 - x0, y1 - y0))
        if self.last is not None:
            self.distance += float(np.hypot(*(s.gt[:2] - self.last.gt[:2])))
        self.pose = {"gt": s.gt, "odom": s.odom}
        if self.matcher is not None:
            self.pose["slam"] = self.matcher.update(s)
        for k, g in self.maps.items():
            p = self.pose[k]
            g.integrate(s, p)
            tr = self.traj[k]
            if not tr or np.hypot(*(p[:2] - tr[-1][:2])) > 0.2:
                tr.append(p.copy())
        for k, lst in self.err.items():
            if not lst or self.distance - lst[-1][0] > 1.0:
                lst.append((self.distance, *pose_error(self.pose[k], s.gt)))
        if self.gt_grid is not None and (not self.timeline or s.t - self.timeline[-1][0] >= 10.0):
            self.timeline.append((s.t, self.distance, coverage(self.maps["gt"], self.gt_grid)))
        self.last = s
        self.scans += 1

    def _make_maps(self, origin, size) -> None:
        self.maps = {k: OccupancyGrid(origin, size, self.cell) for k in self.poses_used}
        if "slam" in self.poses_used:
            self.matcher = ScanMatcher(origin, size)

    # ── 결과 ──
    def scores(self) -> dict[str, MapScore]:
        if self.gt_grid is None:
            return {}
        return {k: score_map(g, self.gt_grid) for k, g in self.maps.items()}

    def error_stats(self, k: str) -> tuple[float, float, float]:
        """(지금 오차 m, 평균 오차 m, 최대 오차 m)."""
        e = np.array([x[1] for x in self.err.get(k, [])] or [0.0])
        now = pose_error(self.pose[k], self.last.gt)[0] if self.last is not None and k in self.pose else 0.0
        return now, float(e.mean()), float(e.max())

    def summary(self) -> str:
        lines = [f"스캔 {self.scans}개, 주행 {self.distance:.0f} m"]
        if self.gt_grid is not None and self.maps:
            t0 = self.timeline[0][0] if self.timeline else 0.0
            lines[0] += (f", 탐색률 {coverage(self.maps['gt'], self.gt_grid):.1%}"
                         f" ({(self.last.t - t0) if self.last else 0:.0f}초)")
        if self.last is not None:
            for k in self.err:
                d, a = pose_error(self.pose[k], self.last.gt)
                _, mean, mx = self.error_stats(k)
                lines.append(f"  위치[{k:4}] 지금 {d:.2f} m / {a:.1f}°, 평균 {mean:.2f} m, 최대 {mx:.2f} m")
        if self.matcher is not None:
            st = self.matcher.stats
            lines.append(f"  스캔 정합: 성공 {st['matched']}, 건너뜀 {st['skipped']}")
        for k, sc in self.scores().items():
            lines.append(f"  지도[{k:4}] {sc}")
        return "\n".join(lines)

    def render(self) -> np.ndarray:
        imgs = []
        scores = self.scores()
        for k, g in self.maps.items():
            last = (self.last, self.pose[k]) if self.last is not None else None
            sc = scores.get(k)
            title = f"{LABELS[k]}  scans={self.scans}  dist={self.distance:.0f} m"
            if k != "gt" and self.last is not None:
                d, a = pose_error(self.pose[k], self.last.gt)
                _, mean, mx = self.error_stats(k)
                title += f" | pose err {d:.2f} m / {a:.1f} deg  (mean {mean:.2f}, max {mx:.2f})"
            else:
                title += " | reference"
            if sc:
                title += f" | known {sc.known_m2:,.0f} m2  occ P {sc.occ_precision:.0%} R {sc.occ_recall:.0%}  free {sc.free_accuracy:.0%}"
            imgs.append(viz.render(g, self.gt_grid, self.traj["gt"], self.traj[k] if k != "gt" else None, last, title=title,
                                   plan=self.overlay if k == "slam" else None))
        if not imgs:
            return np.zeros((10, 10, 3), np.uint8)
        h = max(i.shape[0] for i in imgs)
        imgs = [np.pad(i, ((0, h - i.shape[0]), (0, 4), (0, 0)), constant_values=255) for i in imgs]
        return np.concatenate(imgs, axis=1)
