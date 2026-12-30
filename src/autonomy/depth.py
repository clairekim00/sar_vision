"""깊이 카메라로 '낮은 장애물' 감지: 2D 라이다(높이 0.8 m)가 못 보는 잔해를 격자에 쌓는다.

    깊이 이미지 → (핀홀 모델) 로봇 기준 3D 점 → 바닥 위 높이 z로 분류
        z_block ≤ z ≤ z_top : 낮은 장애물 — 라이다 밑으로 지나가서 안 보이지만 차체(바닥에서 0.55 m 위부터)가 걸림
        z < z_floor         : 바닥 — 그 칸은 비어 있다는 증거 (치워졌거나 잘못 찍힌 장애물을 지움)
        그 사이(z_floor ~ z_block) : 차체 밑으로 타고 넘는 낮은 턱 — 장애물로 안 침
        z > z_top           : 라이다가 이미 보는 높이 — 무시
    칸마다 log-odds로 누적하고, 위치는 스캔 정합 위치(라이다와 같은 시각)를 쓴다. 정답은 평가(score)에만 쓴다.

좌표: 로봇 기준 x 앞, y 왼쪽, z 위. 카메라 광축 = (cos p, 0, -sin p), 이미지 오른쪽 = (0, -1, 0), 이미지 아래 = (-sin p, 0, -cos p).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .grid import OCC, OccupancyGrid
from .sensors import DepthFrame, GtLow

_RAYS: dict[tuple, np.ndarray] = {}


def camera_rays(w: int, h: int, hfov: float, vfov: float, pitch: float) -> np.ndarray:
    """(h, w, 3) 로봇 기준 광선 방향, 광축 성분이 1 (z-depth를 곱하면 3D 점)."""
    key = (w, h, round(hfov, 3), round(vfov, 3), round(pitch, 3))
    r = _RAYS.get(key)
    if r is None:
        fx = (w / 2) / math.tan(math.radians(hfov) / 2)
        fy = (h / 2) / math.tan(math.radians(vfov) / 2)
        xn = (np.arange(w) + 0.5 - w / 2) / fx            # 오른쪽 +
        yn = (np.arange(h) + 0.5 - h / 2) / fy            # 아래 +
        p = math.radians(pitch)
        axis = np.array([math.cos(p), 0.0, -math.sin(p)])
        right = np.array([0.0, -1.0, 0.0])
        down = np.array([-math.sin(p), 0.0, -math.cos(p)])
        r = axis + xn[None, :, None] * right + yn[:, None, None] * down
        _RAYS[key] = r
    return r


def depth_points(f: DepthFrame) -> tuple[np.ndarray, np.ndarray]:
    """깊이 프레임 → ((h, w, 3) 로봇 기준 점 [x 앞, y 왼쪽, z 바닥 위 높이], (h, w) 유효 마스크)."""
    h, w = f.depth.shape
    rays = camera_rays(w, h, f.hfov, f.vfov, f.pitch)
    pts = rays * f.depth[..., None]
    if f.yaw:
        c, s = math.cos(math.radians(f.yaw)), math.sin(math.radians(f.yaw))
        pts = np.stack([c * pts[..., 0] - s * pts[..., 1], s * pts[..., 0] + c * pts[..., 1], pts[..., 2]], -1)
    pts[..., 0] += f.fwd
    pts[..., 1] += f.left
    pts[..., 2] += f.height
    return pts, f.depth > 0.05


def contour(f: DepthFrame, pose: np.ndarray, z_min: float = 0.2, z_max: float = 1.8) -> np.ndarray:
    """화소 열마다 바닥 위 z_min~z_max에서 가장 가까운 점 → 월드 (n, 2), 열 순서 (이웃끼리 묶을 수 있게)."""
    pts, valid = depth_points(f)
    r = np.where(valid & (pts[..., 2] >= z_min) & (pts[..., 2] <= z_max), np.hypot(pts[..., 0], pts[..., 1]), np.inf)
    u = np.nonzero(np.isfinite(r.min(0)))[0]
    p = pts[r.argmin(0)[u], u]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1]], -1)


@dataclass
class LowStats:
    frames: int = 0
    obstacle_px: int = 0
    floor_px: int = 0


class LowObstacleMap:
    def __init__(self, origin, size_m, cell: float = 0.25, z_block: float = 0.45, z_top: float = 0.75, z_floor: float = 0.12,
                 l_occ: float = 0.9, l_free: float = -0.5, l_limit: float = 3.0, threshold: float = 1.0, max_range: float = 4.0):
        self.origin = np.asarray(origin, float)
        self.cell = float(cell)
        self.w = int(math.ceil(size_m[0] / cell))
        self.h = int(math.ceil(size_m[1] / cell))
        self.logodds = np.zeros((self.h, self.w), np.float32)
        self.seen = np.zeros((self.h, self.w), bool)        # 깊이 카메라가 한 번이라도 본 칸 (평가의 재현율 분모)
        self.z_block, self.z_top, self.z_floor = z_block, z_top, z_floor
        self.l_occ, self.l_free, self.l_limit, self.threshold = l_occ, l_free, l_limit, threshold
        self.max_range = max_range
        self.stats = LowStats()

    def _cells(self, xy: np.ndarray) -> np.ndarray:
        """월드 (n, 2) → 중복 없는 칸 번호(행*w+열), 지도 안만."""
        c = np.floor((xy - self.origin) / self.cell).astype(np.int64)
        ok = (c[:, 0] >= 0) & (c[:, 0] < self.w) & (c[:, 1] >= 0) & (c[:, 1] < self.h)
        return np.unique(c[ok, 1] * self.w + c[ok, 0])

    def integrate(self, f: DepthFrame, pose: np.ndarray) -> None:
        pts, valid = depth_points(f)
        z = pts[..., 2]
        valid &= f.depth <= self.max_range
        blocking = valid & (z >= self.z_block) & (z <= self.z_top)
        floor = valid & (z < self.z_floor)
        passable = valid & (z < self.z_top)                 # 보이는 곳 (타고 넘는 턱 포함)
        c, s = math.cos(pose[2]), math.sin(pose[2])

        def world(mask: np.ndarray) -> np.ndarray:
            p = pts[mask]
            return np.stack([pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1]], -1)

        occ = self._cells(world(blocking)) if blocking.any() else np.zeros(0, np.int64)
        free = self._cells(world(floor)) if floor.any() else np.zeros(0, np.int64)
        free = np.setdiff1d(free, occ, assume_unique=True)   # 같은 프레임에서 장애물이 찍힌 칸은 비움 증거에서 뺌
        self.logodds.flat[occ] += self.l_occ
        self.logodds.flat[free] += self.l_free
        np.clip(self.logodds, -self.l_limit, self.l_limit, out=self.logodds)
        if passable.any():
            self.seen.flat[self._cells(world(passable))] = True
        self.stats.frames += 1
        self.stats.obstacle_px += int(blocking.sum())
        self.stats.floor_px += int(floor.sum())

    def mask(self) -> np.ndarray:
        return self.logodds >= self.threshold

    def points(self, exclude: OccupancyGrid | None = None) -> np.ndarray:
        """낮은 장애물 칸 중심 (n, 2). exclude(라이다 지도)가 있으면 라이다가 이미 장애물로 아는 칸(±1칸)은 뺀다 — 벽 아랫부분 중복 제거."""
        m = self.mask()
        ys, xs = np.nonzero(m)
        if not len(xs):
            return np.zeros((0, 2))
        xy = self.origin + (np.stack([xs, ys], -1) + 0.5) * self.cell
        if exclude is not None:
            occ = cv2.dilate((exclude.classify() == OCC).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            c = exclude.to_cell(xy)
            ok = exclude.in_bounds(c)
            keep = np.ones(len(xy), bool)
            keep[ok] = ~occ[c[ok, 1], c[ok, 0]]
            xy = xy[keep]
        return xy

    # ── 평가 (정답은 여기서만 사용) ──
    def score(self, gt: GtLow, lidar_gt: GtGrid | None = None, slack: float = 0.5) -> dict:
        """정답과 비교.
        재현율 = 카메라가 본 정답 낮은 장애물 칸 중 지도에 표시된 비율 (slack m 안에 표시가 있으면 맞음).
        정밀도 = 표시된 칸 중 진짜 장애물(정답 낮은 장애물 + lidar_gt의 벽·기둥) 근처(slack m)인 비율.
        타고 넘는 낮은 턱이나 빈 바닥을 장애물로 표시하면 정밀도가 떨어진다."""
        k = max(1, int(round(slack / self.cell)))
        ker = np.ones((2 * k + 1, 2 * k + 1), np.uint8)
        # 정답 격자를 이 지도 해상도로
        ys, xs = np.mgrid[0:self.h, 0:self.w]
        xy = self.origin + (np.stack([xs, ys], -1) + 0.5) * self.cell
        gc = np.floor((xy - gt.origin) / gt.cell).astype(np.int64)
        gh, gw = gt.occ.shape
        ok = (gc[..., 0] >= 0) & (gc[..., 0] < gw) & (gc[..., 1] >= 0) & (gc[..., 1] < gh)
        g = np.zeros((self.h, self.w), np.uint8)
        g[ok] = gt.occ[gc[..., 1][ok], gc[..., 0][ok]]
        truth = g.copy()                                    # 정밀도의 '진짜 장애물': 낮은 장애물 + 벽·기둥
        if lidar_gt is not None:
            lc = np.floor((xy - lidar_gt.origin) / lidar_gt.cell).astype(np.int64)
            lh, lw = lidar_gt.occ.shape
            lok = (lc[..., 0] >= 0) & (lc[..., 0] < lw) & (lc[..., 1] >= 0) & (lc[..., 1] < lh)
            truth[lok] |= lidar_gt.occ[lc[..., 1][lok], lc[..., 0][lok]]
        pred = self.mask().astype(np.uint8)
        near_pred = cv2.dilate(pred, ker) > 0
        near_gt = cv2.dilate(truth, ker) > 0
        seen_gt = (g > 0) & self.seen
        n_gt, n_pred = int(seen_gt.sum()), int(pred.sum())
        return {"gt_cells_seen": n_gt, "pred_cells": n_pred,
                "recall": float((seen_gt & near_pred).sum() / n_gt) if n_gt else float("nan"),
                "precision": float((pred.astype(bool) & near_gt).sum() / n_pred) if n_pred else float("nan")}
