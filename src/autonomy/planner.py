"""경계(frontier) 탐색과 격자 경로 계획 — 스캔 정합으로 만든 지도만 쓴다 (정답 지도 없음).

    1) 주행 가능 지도: FREE 칸만 지날 수 있음. 장애물(OCC)과 '부딪힌 곳'(bumps)은 로봇 반경만큼 부풀림.
       미관측(UNKNOWN) 칸은 지나가지 않는다 (모르는 곳에 길이 있다고 가정하지 않음).
    2) 경계: 미관측 칸과 맞닿은 FREE 칸. 연결된 덩어리로 묶고 너무 작은 것은 버림.
    3) 로봇에서 모든 칸까지 Dijkstra 거리 → 덩어리마다 '거리 - 크기 보너스'가 가장 작은 경계를 목표로.
    4) 목표까지 경로(8방향) → 시야가 트인 점만 남겨 매끈하게.
실패한 목표(도착 못 함·막힘)는 블랙리스트에 넣어 한동안 다시 고르지 않는다.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from .grid import FREE, OCC, UNKNOWN, OccupancyGrid

SQRT2 = math.sqrt(2.0)
NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


@dataclass
class Frontier:
    cell: tuple[int, int]           # 목표 칸 (col, row)
    xy: np.ndarray                  # 목표 월드 좌표
    size: int                       # 경계 덩어리 칸 수
    dist: float                     # 로봇에서 경로 거리 (m)
    cost: float


@dataclass
class Plan:
    goal: Frontier | None
    path: list[np.ndarray] = field(default_factory=list)     # 월드 좌표 경유점
    frontiers: list[Frontier] = field(default_factory=list)
    reason: str = ""


class FrontierPlanner:
    def __init__(self, robot_radius: float = 0.8, min_frontier: int = 4, size_gain: float = 0.3,
                 min_goal_dist: float = 1.5, blacklist_radius: float = 2.0, blacklist_sec: float = 120.0):
        self.robot_radius = robot_radius
        self.min_frontier = min_frontier
        self.size_gain = size_gain                 # 경계 칸 하나당 거리 m 할인 (큰 미탐색 영역 우선)
        self.min_goal_dist = min_goal_dist
        self.blacklist_radius, self.blacklist_sec = blacklist_radius, blacklist_sec
        self.blacklist: list[tuple[np.ndarray, float]] = []
        self.bumps: list[np.ndarray] = []          # 라이다에 안 보이는데 부딪힌 곳 (낮은 잔해 등)

    # ── 입력 ──
    def add_blacklist(self, xy: np.ndarray, now: float) -> None:
        self.blacklist.append((np.asarray(xy, float).copy(), now))

    def add_bump(self, xy: np.ndarray) -> None:
        self.bumps.append(np.asarray(xy, float).copy())

    # ── 주행 가능 지도 ──
    def traversable(self, grid: OccupancyGrid) -> np.ndarray:
        cls = grid.classify()
        obst = (cls == OCC).astype(np.uint8)
        if self.bumps:
            c = grid.to_cell(np.array(self.bumps))
            ok = grid.in_bounds(c)
            obst[c[ok, 1], c[ok, 0]] = 1
        r = max(1, int(math.ceil(self.robot_radius / grid.cell)))
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        inflated = cv2.dilate(obst, k) > 0
        return (cls == FREE) & ~inflated

    # ── Dijkstra ──
    @staticmethod
    def dijkstra(trav: np.ndarray, start: tuple[int, int]) -> tuple[np.ndarray, np.ndarray]:
        h, w = trav.shape
        dist = np.full((h, w), np.inf, np.float32)
        parent = np.full((h, w), -1, np.int64)
        sx, sy = start
        dist[sy, sx] = 0.0
        pq = [(0.0, sx, sy)]
        while pq:
            d, x, y = heapq.heappop(pq)
            if d > dist[y, x]:
                continue
            for dx, dy, c in NEIGH:
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h and trav[ny, nx]:
                    if dx and dy and not (trav[y, nx] and trav[ny, x]):     # 모서리 끼어 지나가기 금지
                        continue
                    nd = d + c
                    if nd < dist[ny, nx]:
                        dist[ny, nx] = nd
                        parent[ny, nx] = y * w + x
                        heapq.heappush(pq, (nd, nx, ny))
        return dist, parent

    @staticmethod
    def _nearest_trav(trav: np.ndarray, c: tuple[int, int], r: int = 4) -> tuple[int, int] | None:
        """로봇 칸이 부풀린 장애물 안이면(벽에 붙어 있음) 가장 가까운 주행 가능 칸."""
        x, y = c
        h, w = trav.shape
        best, bd = None, 1e9
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h and trav[ny, nx] and dx * dx + dy * dy < bd:
                    best, bd = (nx, ny), dx * dx + dy * dy
        return best

    # ── 계획 ──
    def plan(self, grid: OccupancyGrid, pose: np.ndarray, now: float) -> Plan:
        self.blacklist = [(p, t) for p, t in self.blacklist if now - t < self.blacklist_sec]
        trav = self.traversable(grid)
        rc = tuple(int(v) for v in grid.to_cell(pose[:2]))
        if not grid.in_bounds(np.array(rc)):
            return Plan(None, reason="로봇이 지도 밖")
        start = rc if trav[rc[1], rc[0]] else self._nearest_trav(trav, rc)
        if start is None:
            return Plan(None, reason="로봇 주변에 주행 가능 칸 없음")
        dist, parent = self.dijkstra(trav, start)

        # 경계 칸: FREE이면서 4방향 이웃에 UNKNOWN
        cls = grid.classify()
        unk = (cls == UNKNOWN).astype(np.uint8)
        near_unk = cv2.dilate(unk, np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], np.uint8)) > 0
        frontier = (cls == FREE) & near_unk
        n, labels = cv2.connectedComponents(frontier.astype(np.uint8), connectivity=8)

        cands: list[Frontier] = []
        for k in range(1, n):
            ys, xs = np.nonzero(labels == k)
            if len(xs) < self.min_frontier:
                continue
            # 경계 칸 자체는 장애물 옆이라 부풀린 지도에선 못 갈 수 있음 → 덩어리 근처(3칸)에서 갈 수 있는 가장 가까운 칸
            box = dist[max(ys.min() - 3, 0):ys.max() + 4, max(xs.min() - 3, 0):xs.max() + 4]
            if not np.isfinite(box).any():
                continue
            mask = np.zeros_like(frontier)
            mask[ys, xs] = True
            reach = cv2.dilate(mask.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
            d = np.where(reach, dist, np.inf)
            j = int(np.argmin(d))
            gy, gx = divmod(j, grid.w)
            if not np.isfinite(d[gy, gx]):
                continue
            xy = grid.origin + (np.array([gx, gy]) + 0.5) * grid.cell
            dm = float(d[gy, gx]) * grid.cell
            if dm < self.min_goal_dist:
                continue                                    # 바로 옆 경계: 와서 봤는데도 남은 것 (벽 틈·문 너머처럼 안 보이는 곳)
            if any(np.hypot(*(xy - p)) < self.blacklist_radius for p, _ in self.blacklist):
                continue
            cands.append(Frontier((gx, gy), xy, len(xs), dm, dm - self.size_gain * len(xs) * grid.cell))

        if not cands:
            return Plan(None, reason="갈 수 있는 경계 없음 (탐색 완료 또는 막힘)")
        cands.sort(key=lambda f: f.cost)
        goal = cands[0]
        path = self._path(parent, goal.cell, grid)
        path = self._smooth(path, trav, grid)
        return Plan(goal, path, cands)

    def _path(self, parent: np.ndarray, goal: tuple[int, int], grid: OccupancyGrid) -> list[np.ndarray]:
        w = grid.w
        cells = []
        idx = goal[1] * w + goal[0]
        while idx >= 0:
            y, x = divmod(idx, w)
            cells.append((x, y))
            idx = int(parent[y, x])
        cells.reverse()
        return [grid.origin + (np.array(c) + 0.5) * grid.cell for c in cells]

    @staticmethod
    def _line_free(a: np.ndarray, b: np.ndarray, trav: np.ndarray, grid: OccupancyGrid) -> bool:
        n = max(2, int(np.hypot(*(b - a)) / (grid.cell * 0.5)))
        pts = a[None] + (b - a)[None] * np.linspace(0, 1, n)[:, None]
        c = grid.to_cell(pts)
        return bool(trav[c[:, 1], c[:, 0]].all())

    def _smooth(self, path: list[np.ndarray], trav: np.ndarray, grid: OccupancyGrid) -> list[np.ndarray]:
        if len(path) <= 2:
            return path
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self._line_free(path[i], path[j], trav, grid):
                j -= 1
            out.append(path[j])
            i = j
        return out
