"""경계(frontier) 탐색과 격자 경로 계획 — 스캔 정합으로 만든 지도만 쓴다 (정답 지도 없음).

    1) 비용 지도: FREE 칸만 지날 수 있음. 장애물(OCC)과 '부딪힌 곳'(bumps)에서 lethal_radius(차폭 절반) 안은 못 지나감,
       robot_radius + inflation 안은 지날 수 있지만 가까울수록 비용이 큼 (길 가운데로 다니되, 좁은 곳·DWA가 벽 쪽으로
       비켜 선 뒤에도 길이 끊기지 않게). 미관측(UNKNOWN) 칸은 지나가지 않는다 (모르는 곳에 길이 있다고 가정하지 않음).
    2) 경계: 한 번도 관측 안 된 칸과 맞닿은 FREE 칸. 연결된 덩어리로 묶고 너무 작은 것은 버림.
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
    blacklisted: int = 0            # 실패로 포기해 블랙리스트에 든 경계 덩어리 수 (목표 없음이 '탐색 끝'인지 '막힘'인지 구분)
    unreachable: int = 0            # 경로가 없어 뺀 경계 덩어리 수 (참고용)
    explored: bool = False          # 목표 없음 = 남은 경계가 없음 (블랙리스트·지도 밖·주행 가능 칸 없음 때문이 아님)


class FrontierPlanner:
    def __init__(self, robot_radius: float = 0.8, min_frontier: int = 4, size_gain: float = 0.3,
                 min_goal_dist: float = 1.5, blacklist_radius: float = 2.0, blacklist_sec: float = 120.0,
                 lethal_radius: float = 0.5, inflation: float = 0.6, inflation_cost: float = 8.0,
                 deep_retry: bool = False, deep_min: float = 0.75):
        self.robot_radius = robot_radius
        self.lethal_radius, self.inflation, self.inflation_cost = lethal_radius, inflation, inflation_cost
        self.penalty: np.ndarray | None = None
        self.min_frontier = min_frontier
        self.size_gain = size_gain                 # 경계 칸 하나당 거리 m 할인 (큰 미탐색 영역 우선)
        self.min_goal_dist = min_goal_dist
        self.deep_retry, self.deep_min = deep_retry, deep_min     # 와서 봤는데도 남은 경계: 경계 쪽 칸으로 한 번 더 (_deep_goal)
        self.blacklist_radius, self.blacklist_sec = blacklist_radius, blacklist_sec
        self.blacklist: list[tuple[np.ndarray, float, bool]] = []    # (위치, 시각, 실패로 포기했나 — False면 도착해서 넣은 것)
        self.bumps: list[np.ndarray] = []          # 라이다에 안 보이는데 부딪힌 곳 (낮은 잔해 등)
        self.low: np.ndarray | None = None         # 깊이 카메라가 본 낮은 장애물 칸 중심 (n, 2) — 매 스캔 새로 받음 (depth.py)
        self.closed: list[np.ndarray] = []         # 복귀 중 가까이 가 보니 막혀 있던 옛 경로 점 (bumps처럼 장애물, explore._close_gap)
        self.drop_specks = 0                       # >0: 이 칸 수 이하로 외따로 떨어진 장애물 덩어리는 빈 칸으로 봄 (복귀 경로 없음 때만, explore.py)

    # ── 입력 ──
    def add_blacklist(self, xy: np.ndarray, now: float, failed: bool = True) -> None:
        """failed=False: 도착했는데 경계가 남은 목표 (볼 수 없는 곳). 목표 없음이 '막힘'인지 가를 때 이건 세지 않음."""
        self.blacklist.append((np.asarray(xy, float).copy(), now, failed))

    def add_bump(self, xy: np.ndarray) -> None:
        self.bumps.append(np.asarray(xy, float).copy())

    # ── 주행 가능 지도 ──
    def traversable(self, grid: OccupancyGrid) -> np.ndarray:
        """지날 수 있는 칸 (bool). 칸별 추가 비용은 self.penalty (0 = 장애물에서 충분히 멂)."""
        cls = grid.classify()
        occ = cls == OCC
        free = cls == FREE
        if self.drop_specks:
            # 지나간 사람이 문에 남긴 한 칸짜리 자국이 길을 끊음 (2026-12-21 sim2d found-verify s3). 진짜 장애물이면 DWA가 라이다로 피함
            _, lab, st, _ = cv2.connectedComponentsWithStats(occ.astype(np.uint8), connectivity=8)
            speck = occ & (st[lab, cv2.CC_STAT_AREA] <= self.drop_specks)
            occ, free = occ & ~speck, free | speck
        obst = occ.astype(np.uint8)
        for pts in (self.bumps, self.closed):
            if not pts:
                continue
            c = grid.to_cell(np.array(pts))
            ok = grid.in_bounds(c)
            obst[c[ok, 1], c[ok, 0]] = 1
        if self.low is not None and len(self.low):
            c = grid.to_cell(self.low)
            ok = grid.in_bounds(c)
            obst[c[ok, 1], c[ok, 0]] = 1
        # 장애물 칸 중심까지 거리 (m)
        d = cv2.distanceTransform((1 - obst).astype(np.uint8), cv2.DIST_L2, 5) * grid.cell
        lethal = d < max(self.lethal_radius, grid.cell * 0.99) + 0.01
        far = self.robot_radius + self.inflation
        self.penalty = (self.inflation_cost * np.clip((far - d) / (far - self.lethal_radius), 0, 1)).astype(np.float32)
        return free & ~lethal

    # ── Dijkstra ──
    @staticmethod
    def dijkstra(trav: np.ndarray, start: tuple[int, int], penalty: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
        h, w = trav.shape
        pen = penalty if penalty is not None else np.zeros((h, w), np.float32)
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
                    nd = d + c * (1.0 + float(pen[ny, nx]))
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

    def _deep_goal(self, mask: np.ndarray, reach: np.ndarray, dist: np.ndarray, grid: OccupancyGrid, pose: np.ndarray):
        """경계 덩어리(mask) 근처 갈 수 있는 칸 중 경계에 가장 가까운 칸 (같으면 경로가 짧은 칸).
        로봇이나 이미 도착했던 목표에서 deep_min m 안이면 None (더 다가갈 데가 없음 → 같은 목표 반복 방지)."""
        ok = reach & np.isfinite(dist)
        if not ok.any():
            return None
        ft = cv2.distanceTransform((~mask).astype(np.uint8), cv2.DIST_L2, 3)
        score = np.where(ok, ft + 0.01 * np.where(ok, dist, 0.0), np.inf)
        gy, gx = divmod(int(np.argmin(score)), grid.w)
        xy = grid.origin + (np.array([gx, gy]) + 0.5) * grid.cell
        if np.hypot(*(xy - pose[:2])) < self.deep_min:
            return None
        if any(not failed and np.hypot(*(xy - p)) < self.deep_min for p, _, failed in self.blacklist):
            return None
        return (gx, gy), xy, float(dist[gy, gx]) * grid.cell

    # ── 계획 ──
    def plan(self, grid: OccupancyGrid, pose: np.ndarray, now: float) -> Plan:
        self.blacklist = [b for b in self.blacklist if now - b[1] < self.blacklist_sec]
        trav = self.traversable(grid)
        rc = tuple(int(v) for v in grid.to_cell(pose[:2]))
        if not grid.in_bounds(np.array(rc)):
            return Plan(None, reason="로봇이 지도 밖")
        start = rc if trav[rc[1], rc[0]] else self._nearest_trav(trav, rc)
        if start is None:
            return Plan(None, reason="로봇 주변에 주행 가능 칸 없음")
        dist, parent = self.dijkstra(trav, start, self.penalty)

        # 경계 칸: FREE이면서 4방향 이웃에 UNKNOWN
        cls = grid.classify()
        unk = ((cls == UNKNOWN) & ~grid.seen).astype(np.uint8)      # 한 번도 안 본 칸만 (물체가 지나간 칸 제외)
        near_unk = cv2.dilate(unk, np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], np.uint8)) > 0
        frontier = (cls == FREE) & near_unk
        n, labels = cv2.connectedComponents(frontier.astype(np.uint8), connectivity=8)

        cands: list[Frontier] = []
        n_bl = n_unreach = 0
        for k in range(1, n):
            ys, xs = np.nonzero(labels == k)
            if len(xs) < self.min_frontier:
                continue
            # 경계 칸 자체는 장애물 옆이라 부풀린 지도에선 못 갈 수 있음 → 덩어리 근처(3칸)에서 갈 수 있는 가장 가까운 칸
            box = dist[max(ys.min() - 3, 0):ys.max() + 4, max(xs.min() - 3, 0):xs.max() + 4]
            if not np.isfinite(box).any():
                n_unreach += 1
                continue
            mask = np.zeros_like(frontier)
            mask[ys, xs] = True
            reach = cv2.dilate(mask.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
            d = np.where(reach, dist, np.inf)
            j = int(np.argmin(d))
            gy, gx = divmod(j, grid.w)
            if not np.isfinite(d[gy, gx]):
                n_unreach += 1
                continue
            xy = grid.origin + (np.array([gx, gy]) + 0.5) * grid.cell
            dm = float(d[gy, gx]) * grid.cell
            # 바로 옆 경계이거나 이미 도착했던 목표 = 와서 봤는데도 남은 것 (벽 틈·문 너머처럼 안 보이는 곳) → 버림.
            # deep_retry: 가까운 쪽 칸은 모퉁이 앞이라 너머가 안 보일 수 있음 → 경계에 가장 가까운 칸으로 한 번 더 (2026-12-09 좁은 통로).
            # 방 세계 평가에서 low-depth·clean-depth가 나빠져 기본은 끔 (worklog 12-09)
            retry = False
            if dm < self.min_goal_dist:
                if not self.deep_retry:
                    continue
                retry = True
            near = [failed for p, _, failed in self.blacklist if np.hypot(*(xy - p)) < self.blacklist_radius]
            if near and (any(near) or not self.deep_retry):
                n_bl += any(near)                           # 실패로 포기한 목표만 '막힘'으로 셈 (도착해서 넣은 것은 볼 수 없는 곳)
                continue
            if retry or near:
                deep = self._deep_goal(mask, reach, dist, grid, pose)
                if deep is None:
                    continue
                (gx, gy), xy, dm = deep
            cands.append(Frontier((gx, gy), xy, len(xs), dm, dm - self.size_gain * len(xs) * grid.cell))

        if not cands:
            why = f"남은 경계가 모두 블랙리스트, 그중 {n_bl}개는 실패로 포기 (막힘)" if n_bl else "갈 수 있는 경계 없음 (탐색 완료)"
            return Plan(None, reason=why, blacklisted=n_bl, unreachable=n_unreach, explored=not n_bl)
        cands.sort(key=lambda f: f.cost)
        goal = cands[0]
        path = self._path(parent, goal.cell, grid)
        path = self._smooth(path, trav & (self.penalty <= 0.5), grid)
        return Plan(goal, path, cands)

    def plan_view(self, grid: OccupancyGrid, pose: np.ndarray, target: np.ndarray, r_min: float = 4.0, r_max: float = 8.0) -> Plan:
        """target(의심 생존자 위치)이 r_min~r_max m 거리에서 장애물 없이 보이는 주행 가능 칸 중 경로가 가장 짧은 곳으로 가는 계획.
        r_min: Locator가 3 m 안 관측은 버리므로(박스가 잘림) 그보다 멀리 섬."""
        trav = self.traversable(grid)
        rc = tuple(int(v) for v in grid.to_cell(pose[:2]))
        if not grid.in_bounds(np.array(rc)):
            return Plan(None, reason="로봇이 지도 밖")
        start = rc if trav[rc[1], rc[0]] else self._nearest_trav(trav, rc)
        if start is None:
            return Plan(None, reason="로봇 주변에 주행 가능 칸 없음")
        dist, parent = self.dijkstra(trav, start, self.penalty)
        ys, xs = np.mgrid[0:grid.h, 0:grid.w]
        cx = grid.origin[0] + (xs + 0.5) * grid.cell
        cy = grid.origin[1] + (ys + 0.5) * grid.cell
        r = np.hypot(cx - target[0], cy - target[1])
        ring = np.isfinite(dist) & (r >= r_min) & (r <= r_max)
        if not ring.any():
            return Plan(None, reason="볼 자리까지 경로 없음")
        occ = grid.classify() == OCC
        order = np.argsort(np.where(ring, dist, np.inf), axis=None)
        for j in order[:200]:                                   # 가까운 순으로 시야 확인 (장애물 칸을 지나지 않는 직선)
            gy, gx = divmod(int(j), grid.w)
            if not ring[gy, gx]:
                break
            xy = np.array([cx[gy, gx], cy[gy, gx]])
            near = np.asarray(target, float) + (xy - target) / max(r[gy, gx], 1e-6) * 0.6    # 사람 칸 자체는 장애물일 수 있어 0.6 m 앞까지만
            if self._line_free(xy, near, ~occ, grid):
                path = self._smooth(self._path(parent, (gx, gy), grid), trav & (self.penalty <= 0.5), grid)
                dm = float(dist[gy, gx]) * grid.cell
                return Plan(Frontier((gx, gy), xy, 0, dm, dm), path)
        return Plan(None, reason="보이는 자리 없음")

    def plan_to(self, grid: OccupancyGrid, pose: np.ndarray, target: np.ndarray, r: float = 1.5) -> Plan:
        """target(출발점 등)으로 가는 계획. target 칸이 부풀린 장애물 안이면 r m 안에서 target에 가장 가까운 주행 가능 칸으로.
        goal.dist = 경로 길이 (m, 장애물 근처 벌점 뺀 실제 거리 아님: 벌점 포함 비용은 goal.cost)."""
        trav = self.traversable(grid)
        rc = tuple(int(v) for v in grid.to_cell(pose[:2]))
        if not grid.in_bounds(np.array(rc)):
            return Plan(None, reason="로봇이 지도 밖")
        start = rc if trav[rc[1], rc[0]] else self._nearest_trav(trav, rc)
        if start is None:
            return Plan(None, reason="로봇 주변에 주행 가능 칸 없음")
        dist, parent = self.dijkstra(trav, start, self.penalty)
        ys, xs = np.mgrid[0:grid.h, 0:grid.w]
        cx = grid.origin[0] + (xs + 0.5) * grid.cell
        cy = grid.origin[1] + (ys + 0.5) * grid.cell
        rt = np.hypot(cx - target[0], cy - target[1])
        near = np.isfinite(dist) & (rt <= r)
        if not near.any():
            return Plan(None, reason="목표까지 경로 없음")
        j = int(np.argmin(np.where(near, rt, np.inf)))          # 갈 수 있는 칸 중 target에 가장 가까운 칸
        gy, gx = divmod(j, grid.w)
        cells = self._path(parent, (gx, gy), grid)
        length = float(sum(np.hypot(*(b - a)) for a, b in zip(cells, cells[1:])))
        path = self._smooth(cells, trav & (self.penalty <= 0.5), grid)
        xy = np.array([cx[gy, gx], cy[gy, gx]])
        return Plan(Frontier((gx, gy), xy, 0, length, float(dist[gy, gx]) * grid.cell), path)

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
        """trav = 장애물에서 넉넉히 먼 칸. 그런 칸만 지나는 직선으로 경유점을 건너뜀 (벽 모서리를 깎지 않게)."""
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
