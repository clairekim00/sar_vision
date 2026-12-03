"""확률 점유 격자 (occupancy grid, log-odds).

라이다 빔마다: 로봇에서 끝점 직전까지 칸은 '비어 있음' 쪽으로, 끝점 칸은 '장애물' 쪽으로 갱신한다.
반사가 없는 빔(0)은 range_max까지 비어 있다고 본다 (단, 끝점은 장애물로 표시하지 않음).
이미 확실히 빈 칸(log-odds <= settled_free)에 찍힌 끝점은 l_occ_settled만큼만 올린다: 지나가는 사람·차는 자국을 남기지 않고
(0.5 m 칸을 지나는 몇 스캔으로는 빈 칸 그대로), 멈춰 선 물체는 약 1.5초 뒤 장애물이 된다.
seen: 한 번이라도 관측된 칸 — 경계(frontier)는 '한 번도 안 본 칸' 옆만 (물체가 지나간 칸이 잠깐 미관측 값으로 내려가도 경계가 아님).
"""

from __future__ import annotations

import numpy as np

from .sensors import Scan

UNKNOWN, FREE, OCC = -1, 0, 1


class OccupancyGrid:
    def __init__(self, origin: tuple[float, float], size_m: tuple[float, float], cell: float = 0.5,
                 l_occ: float = 0.85, l_free: float = -0.4, l_min: float = -4.0, l_max: float = 4.0,
                 free_range: float | None = 20.0, settled_free: float = -1.0, l_occ_settled: float = 0.3):
        self.origin = np.asarray(origin, dtype=float)
        self.cell = float(cell)
        self.w = int(np.ceil(size_m[0] / cell))
        self.h = int(np.ceil(size_m[1] / cell))
        self.logodds = np.zeros((self.h, self.w), dtype=np.float32)
        self.hits = np.zeros((self.h, self.w), dtype=np.uint16)     # 장애물로 관측된 횟수 (진단용)
        self.seen = np.zeros((self.h, self.w), dtype=bool)
        self.settled_free, self.l_occ_settled = settled_free, l_occ_settled
        self.l_occ, self.l_free, self.l_min, self.l_max = l_occ, l_free, l_min, l_max
        self.free_range = free_range        # 반사 없는 빔을 이 거리까지만 비어 있다고 봄 (None = range_max)
        self.scans = 0

    # ── 좌표 변환 ──
    def to_cell(self, xy: np.ndarray) -> np.ndarray:
        """월드 (…, 2) → 칸 인덱스 (…, 2) [col, row]."""
        return np.floor((xy - self.origin) / self.cell).astype(np.int64)

    def in_bounds(self, c: np.ndarray) -> np.ndarray:
        return (c[..., 0] >= 0) & (c[..., 0] < self.w) & (c[..., 1] >= 0) & (c[..., 1] < self.h)

    # ── 갱신 ──
    def integrate(self, scan: Scan, pose: np.ndarray) -> None:
        """pose (x, y, θ)에서 찍은 scan을 지도에 반영."""
        x, y, th = float(pose[0]), float(pose[1]), float(pose[2])
        r = scan.ranges
        hit = r > 0
        rng = np.where(hit, r, self.free_range or scan.range_max).astype(np.float32)
        a = th + scan.angles
        dx, dy = np.cos(a), np.sin(a)

        # 빈 칸: 빔을 따라 칸 크기의 절반 간격으로 샘플 (끝점 한 칸 앞까지)
        step = self.cell * 0.5
        n_max = int(np.ceil(rng.max() / step))
        t = np.arange(n_max, dtype=np.float32) * step                       # (k,)
        valid = t[None, :] < (rng[:, None] - self.cell)                     # (beams, k)
        px = x + dx[:, None] * t[None, :]
        py = y + dy[:, None] * t[None, :]
        cells = self.to_cell(np.stack([px[valid], py[valid]], axis=-1))
        cells = cells[self.in_bounds(cells)]
        if len(cells):
            # 한 스캔에서 같은 칸은 한 번만 비어 있음으로 갱신
            flat = np.unique(cells[:, 1] * self.w + cells[:, 0])
            self.logodds.flat[flat] += self.l_free
            self.seen.flat[flat] = True

        # 장애물 칸: 반사가 있는 빔의 끝점
        if hit.any():
            ends = self.to_cell(np.stack([x + dx[hit] * r[hit], y + dy[hit] * r[hit]], axis=-1))
            ends = ends[self.in_bounds(ends)]
            flat = np.unique(ends[:, 1] * self.w + ends[:, 0])
            # 끝점 칸은 위의 빈 칸 갱신에서 빠져 있음 (rng - cell 앞까지). 갱신 전 값으로 '확실히 빈 칸'인지 판단
            settled = self.logodds.flat[flat] <= self.settled_free
            self.logodds.flat[flat] += np.where(settled, self.l_occ_settled, self.l_occ).astype(np.float32)
            self.seen.flat[flat] = True
            self.hits.flat[flat] += 1

        np.clip(self.logodds, self.l_min, self.l_max, out=self.logodds)
        self.scans += 1

    # ── 읽기 ──
    def classify(self, occ_th: float = 0.6, free_th: float = -0.6) -> np.ndarray:
        """칸 상태: UNKNOWN / FREE / OCC (h, w) int8."""
        out = np.full((self.h, self.w), UNKNOWN, dtype=np.int8)
        out[self.logodds <= free_th] = FREE
        out[self.logodds >= occ_th] = OCC
        return out

    def probability(self) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-self.logodds))
