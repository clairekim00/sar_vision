"""경로 추종 (pure pursuit) + 라이다 근거리 정지.

    - 앞쪽 lookahead m 지점을 향해 곡률 = 2·sin(α)/L 로 회전. 방향 차이가 크면 제자리 회전.
    - 마지막 라이다 스캔에서 진행 방향 앞 통로(차폭 + 여유, 길이 stop_dist)에 점이 있으면 전진 멈춤
      (회피는 dwa.py의 DWAFollower. 이 클래스는 비교 기준 — 멈추고 다시 계획하게 신호만 줌)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .sensors import Scan
from .slam import wrap


@dataclass
class Command:
    lin: float
    ang: float
    blocked: bool = False       # 앞이 막혀 멈춤
    done: bool = False          # 경로 끝 도착
    dynamic: bool = False       # 움직이는 물체 때문에 막힘·양보 (다시 계획하지 말고 기다림)


class PathFollower:
    def __init__(self, v_max: float = 1.0, w_max: float = 1.2, lookahead: float = 1.5, goal_tol: float = 0.8,
                 rotate_in_place: float = math.radians(50), half_width: float = 0.6, stop_dist: float = 0.5):
        self.v_max, self.w_max, self.lookahead, self.goal_tol = v_max, w_max, lookahead, goal_tol
        self.rotate_in_place = rotate_in_place
        self.half_width, self.stop_dist = half_width, stop_dist
        self.path: list[np.ndarray] = []
        self.idx = 0

    def set_path(self, path: list[np.ndarray]) -> None:
        self.path = [np.asarray(p, float) for p in path]
        self.idx = 0

    def _target(self, pose: np.ndarray) -> np.ndarray:
        # 지나간 경유점 건너뛰기
        while self.idx < len(self.path) - 1 and np.hypot(*(self.path[self.idx] - pose[:2])) < self.lookahead:
            self.idx += 1
        return self.path[self.idx]

    def front_blocked(self, scan: Scan | None) -> bool:
        if scan is None:
            return False
        r = scan.ranges
        ok = r > 0.05
        a = scan.angles[ok]
        x, y = np.cos(a) * r[ok], np.sin(a) * r[ok]       # 로봇 기준 (x 앞, y 왼쪽)
        front = 0.75                                          # 차체 앞 끝
        return bool(((x > 0) & (x < front + self.stop_dist) & (np.abs(y) < self.half_width + 0.05)).any())

    def step(self, pose: np.ndarray, scan: Scan | None, tracks=None, extra=None) -> Command:
        if not self.path:
            return Command(0.0, 0.0, done=True)
        goal = self.path[-1]
        if np.hypot(*(goal - pose[:2])) < self.goal_tol:
            return Command(0.0, 0.0, done=True)
        tgt = self._target(pose)
        d = tgt - pose[:2]
        alpha = wrap(math.atan2(d[1], d[0]) - pose[2])
        if abs(alpha) > self.rotate_in_place:
            return Command(0.0, math.copysign(self.w_max * 0.8, alpha))
        L = max(float(np.hypot(*d)), 0.5)
        v = self.v_max * max(0.3, math.cos(alpha))
        dist_goal = float(np.hypot(*(goal - pose[:2])))
        v = min(v, 0.4 + 0.5 * dist_goal)                   # 목표 근처에서 감속
        w = float(np.clip(2.0 * v * math.sin(alpha) / L, -self.w_max, self.w_max))
        if self.front_blocked(scan):
            return Command(0.0, w if abs(alpha) > 0.2 else 0.0, blocked=True)
        return Command(v, w)
