"""움직이는 장애물 추적 (구조대원·들것·구급차 등) — 라이다와 스캔 정합 지도만 쓴다.

    1) 이번 스캔 끝점을 스캔 정합 위치로 월드 좌표에 놓는다.
    2) 지도에서 이미 '확실히 빈 칸'(log-odds가 충분히 낮고 3x3 이웃에 장애물 없음)에 찍힌 점 = 움직이는 물체 후보.
       (가만히 있는 물체는 지도에 장애물로 쌓이므로 여기 안 걸림. 위치 오차로 벽 점이 옆 칸에 찍히는 것은 이웃 검사로 거름)
    3) 이웃 빔끼리 가까운 점을 묶어 덩어리 → 중심·반경
    4) 이전 트랙과 가장 가까운 것끼리 짝지어 속도를 지수 평균으로 추정. max_age초 안 보이면 삭제.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from .grid import OccupancyGrid
from .sensors import Scan


@dataclass
class Track:
    id: int
    pos: np.ndarray                 # 월드 (x, y)
    vel: np.ndarray = field(default_factory=lambda: np.zeros(2))
    radius: float = 0.4
    t: float = 0.0                  # 마지막으로 본 시각
    hits: int = 1
    origin: np.ndarray | None = None   # 후방 카메라로만 찾은 물체의 첫 위치 (라이다 트랙은 None)

    @property
    def speed(self) -> float:
        return float(np.hypot(*self.vel))

    def predict(self, dt: float) -> np.ndarray:
        return self.pos + self.vel * dt


class ObstacleTracker:
    def __init__(self, max_range: float = 15.0, free_logodds: float = -1.0, cluster_gap: float = 0.5,
                 gate: float = 1.2, max_age: float = 1.0, min_hits: int = 5, min_speed: float = 0.4,
                 min_shift: float = 0.6):
        self.max_range, self.free_logodds = max_range, free_logodds
        self.cluster_gap, self.gate = cluster_gap, gate
        self.max_age, self.min_hits, self.min_speed = max_age, min_hits, min_speed
        self.min_shift = min_shift
        self.tracks: list[Track] = []
        self._next = 1
        self.last_points = np.zeros((0, 2))      # 이번 스캔의 움직이는 물체 후보 점 (그림용)

    def moving(self) -> list[Track]:
        """확인된(여러 번 본) 트랙 중 움직이는 것."""
        # 후방 카메라 물체는 지도에 없는 낮은 잔해일 수 있음: 보이는 면이 바뀌어 생긴 속도를 거르려고 실제로 옮겨 간 것만
        return [t for t in self.tracks if t.hits >= self.min_hits and t.speed >= self.min_speed
                and (t.origin is None or np.hypot(*(t.pos - t.origin)) >= self.min_shift)]

    def confirmed(self) -> list[Track]:
        return [t for t in self.tracks if t.hits >= self.min_hits]

    def _dynamic_points(self, scan: Scan, pose: np.ndarray, grid: OccupancyGrid) -> np.ndarray:
        r = scan.ranges
        ok = (r > 0.05) & (r < self.max_range)
        if not ok.any():
            return np.zeros((0, 2))
        a = pose[2] + scan.angles[ok]
        return self._in_free(pose[:2] + np.stack([np.cos(a), np.sin(a)], -1) * r[ok, None], grid)

    def _in_free(self, pts: np.ndarray, grid: OccupancyGrid) -> np.ndarray:
        c = grid.to_cell(pts)
        inb = grid.in_bounds(c)
        lo = grid.logodds
        # 이웃 3x3 중 가장 큰 log-odds (장애물 가까이면 큼) — 그 값도 확실히 빈 칸이어야 함
        near = cv2.dilate(lo, np.ones((3, 3), np.uint8))
        dyn = np.zeros(len(pts), bool)
        cc = c[inb]
        # 지도에는 이 스캔이 이미 반영됨: 끝점 칸은 최대 +l_occ 됐으므로 그만큼 빼고 판단 (확실히 빈 칸이면 덜 올라가
        # 있으므로 더 빈 쪽으로 보게 됨 — 어차피 그런 칸은 갱신 전에도 free_logodds 아래라 결과 같음)
        own = lo[cc[:, 1], cc[:, 0]] - grid.l_occ
        nb = np.maximum(near[cc[:, 1], cc[:, 0]] - grid.l_occ, own)
        dyn[np.nonzero(inb)[0]] = (own <= self.free_logodds) & (nb <= self.free_logodds)
        return pts[dyn]

    def _clusters(self, pts: np.ndarray) -> list[tuple[np.ndarray, float]]:
        if len(pts) == 0:
            return []
        out, start = [], 0
        gaps = np.hypot(*(np.diff(pts, axis=0).T)) if len(pts) > 1 else np.zeros(0)
        for i in range(len(pts)):
            if i == len(pts) - 1 or gaps[i] > self.cluster_gap:
                seg = pts[start:i + 1]
                if len(seg) >= 2:
                    c = seg.mean(0)
                    out.append((c, float(np.hypot(*(seg - c).T).max()) + 0.15))
                start = i + 1
        return out

    def update(self, scan: Scan, pose: np.ndarray, grid: OccupancyGrid, now: float, rear: np.ndarray | None = None) -> list[Track]:
        """rear: 후방 깊이 카메라 점 (월드). 라이다(높이 0.8 m)가 이미 잡은 물체 옆 것은 버리고 나머지만 더한다."""
        pts = self._dynamic_points(scan, pose, grid)
        self.last_points = pts
        dets = self._clusters(pts)
        n_lidar = len(dets)
        if rear is not None and len(rear):
            dets += [(c, rad) for c, rad in self._clusters(self._in_free(rear, grid))
                     if all(np.hypot(*(c - q)) > rad + qr + 0.3 for q, qr in dets[:n_lidar])]
        used = set()
        # 트랙마다 예측 위치에서 가장 가까운 덩어리 (빠른 것 먼저)
        for tr in sorted(self.tracks, key=lambda t: -t.speed):
            dt = max(now - tr.t, 1e-3)
            pred = tr.predict(dt)
            best, bd = None, self.gate + tr.speed * dt * 0.5
            for j, (c, _) in enumerate(dets):
                if j in used:
                    continue
                d = float(np.hypot(*(c - pred)))
                if d < bd:
                    best, bd = j, d
            if best is None:
                continue
            used.add(best)
            c, rad = dets[best]
            if best < n_lidar:
                tr.origin = None
            if dt > 0.03:
                v_new = (c - tr.pos) / dt
                sp = float(np.hypot(*v_new))
                if sp > 15.0:
                    v_new *= 15.0 / sp
                a = 0.5 if tr.hits >= 2 else 1.0
                tr.vel = (1 - a) * tr.vel + a * v_new
            tr.pos = c
            tr.radius = 0.7 * tr.radius + 0.3 * rad if tr.hits > 1 else rad
            tr.t = now
            tr.hits += 1
        for j, (c, rad) in enumerate(dets):
            if j not in used:
                self.tracks.append(Track(self._next, c, radius=rad, t=now, origin=None if j < n_lidar else c))
                self._next += 1
        self.tracks = [t for t in self.tracks if now - t.t <= self.max_age]
        return self.tracks
