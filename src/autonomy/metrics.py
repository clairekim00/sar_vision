"""만든 지도와 위치 추정을 정답과 비교.

지도 (정답 격자와 같은 칸으로 맞춰 비교, 장애물은 1칸 허용 오차):
    - 관측 면적: FREE 또는 OCC로 판정된 칸의 넓이 (m²)
    - 장애물 정밀도: 지도에서 OCC인 칸 중 정답 장애물(±1칸)이 있는 비율 — 낮으면 '없는 벽'을 그림
    - 장애물 재현율: 관측 범위 안 정답 장애물 칸 중 지도에서 OCC(±1칸)로 잡힌 비율 — 낮으면 벽을 놓침
    - 빈 칸 정확도: 지도에서 FREE인 칸 중 정답도 비어 있는 비율 — 낮으면 장애물을 지나갈 수 있다고 착각
위치: 추정 위치와 정답의 거리 오차, 방향 오차.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .grid import FREE, OCC, OccupancyGrid
from .sensors import GtGrid


def _dilate(mask: np.ndarray, r: int = 1) -> np.ndarray:
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx or dy:
                out |= np.roll(np.roll(mask, dy, axis=0), dx, axis=1)
    return out


def resample_to(grid: OccupancyGrid, gt: GtGrid) -> np.ndarray:
    """지도 상태(UNKNOWN/FREE/OCC)를 정답 격자 칸에 맞춰 다시 뽑음 (칸 중심 최근접)."""
    h, w = gt.occ.shape
    xs = gt.origin[0] + (np.arange(w) + 0.5) * gt.cell
    ys = gt.origin[1] + (np.arange(h) + 0.5) * gt.cell
    X, Y = np.meshgrid(xs, ys)
    c = grid.to_cell(np.stack([X, Y], axis=-1))
    ok = grid.in_bounds(c)
    state = np.full((h, w), -1, dtype=np.int8)
    cls = grid.classify()
    state[ok] = cls[c[..., 1][ok], c[..., 0][ok]]
    return state


@dataclass
class MapScore:
    known_m2: float
    occ_precision: float
    occ_recall: float
    free_accuracy: float
    gt_occ_seen: int

    def __str__(self) -> str:
        return (f"관측 {self.known_m2:,.0f} m² | 장애물 정밀도 {self.occ_precision:.1%} 재현율 {self.occ_recall:.1%} "
                f"| 빈 칸 정확도 {self.free_accuracy:.1%}")


def score_map(grid: OccupancyGrid, gt: GtGrid) -> MapScore:
    state = resample_to(grid, gt)
    gt_occ = gt.occ.astype(bool)
    occ, free = state == OCC, state == FREE
    known = occ | free
    gt_occ_d = _dilate(gt_occ)
    occ_d = _dilate(occ)
    seen_gt = gt_occ & _dilate(known)            # 관측 범위 안(경계 포함)의 정답 장애물
    prec = (occ & gt_occ_d).sum() / max(occ.sum(), 1)
    rec = (seen_gt & occ_d).sum() / max(seen_gt.sum(), 1)
    free_acc = (free & ~gt_occ).sum() / max(free.sum(), 1)
    return MapScore(float(known.sum() * gt.cell ** 2), float(prec), float(rec), float(free_acc), int(seen_gt.sum()))


def coverage(grid: OccupancyGrid, gt: GtGrid) -> float:
    """탐색률: 정답에서 빈 칸 중 지도에서 FREE로 판정된 비율 (건물 안·막힌 곳 등 갈 수 없는 곳도 분모에 들어감)."""
    state = resample_to(grid, gt)
    free_gt = gt.occ == 0
    return float((free_gt & (state == FREE)).sum() / max(free_gt.sum(), 1))


def pose_error(est: np.ndarray, gt: np.ndarray) -> tuple[float, float]:
    """(거리 오차 m, 방향 오차 도)."""
    d = float(np.hypot(est[0] - gt[0], est[1] - gt[1]))
    a = float(np.degrees(abs((est[2] - gt[2] + np.pi) % (2 * np.pi) - np.pi)))
    return d, a
