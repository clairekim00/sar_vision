"""스캔 정합(scan-to-map matching)으로 주행 기록 위치를 보정.

매 스캔:
    1) 예측: 이전 추정 위치 ⊕ (주행 기록 이동량)
    2) 정합: 지금까지 쌓은 장애물 점으로 만든 likelihood field(벽에서 가까울수록 1)에
       새 스캔 끝점을 겹쳐 보며 예측 주변(거친 → 촘촘한 격자 탐색)에서 점수가 가장 높은 위치를 찾음
    3) 찾은 위치로 끝점을 고해상도 장애물 점 지도(hits)에 쌓음
정답 위치는 쓰지 않는다.

    likelihood field: 0.1 m 칸, 로봇 주변 ±window m만 잘라서 거리 변환 (scan마다 다시 만들지 않고, 지도가 충분히 바뀌었을 때만)
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .sensors import Scan


def wrap(a: float) -> float:
    return (a + np.pi) % (2 * np.pi) - np.pi


def relative(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """b를 a 기준 좌표로 (a⁻¹ ⊕ b)."""
    c, s = np.cos(a[2]), np.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def compose(a: np.ndarray, d: np.ndarray) -> np.ndarray:
    """a ⊕ d."""
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], wrap(a[2] + d[2])])


@dataclass
class MatchInfo:
    matched: bool
    score: float            # 최적 위치에서 끝점 평균 likelihood (0~1)
    pred_score: float       # 예측 위치에서의 점수
    correction: np.ndarray  # 예측 → 정합 보정량 (x, y, θ)


class ScanMatcher:
    def __init__(self, origin, size_m, res: float = 0.1, window: float = 32.0, sigma: float = 0.15,
                 max_range: float = 25.0, beam_step: int = 2, min_points: int = 300,
                 search_xy: float = 0.4, search_th: float = np.radians(4.0), odom_weight: float = 0.02,
                 min_score: float = 0.25, min_gain: float = 0.01):
        self.origin = np.asarray(origin, float)
        self.res = res
        self.w = int(np.ceil(size_m[0] / res))
        self.h = int(np.ceil(size_m[1] / res))
        self.hits = np.zeros((self.h, self.w), np.uint8)        # 장애물로 관측된 횟수 (포화 255)
        self.window, self.sigma, self.max_range, self.beam_step = window, sigma, max_range, beam_step
        self.min_points, self.search_xy, self.search_th = min_points, search_xy, search_th
        self.odom_weight, self.min_score = odom_weight, min_score
        self.min_gain = min_gain            # 예측 위치보다 점수가 이만큼 이상 좋아야 보정 (특징 적은 곳에서 조금씩 흘러가지 않게)
        self.pose: np.ndarray | None = None
        self._odom_prev: np.ndarray | None = None
        self._field: np.ndarray | None = None
        self._field_org = np.zeros(2, int)                        # 잘라 낸 field의 (col, row) 시작
        self._field_center = np.zeros(2)
        self._field_age = 0
        self.n_points = 0
        self.last: MatchInfo | None = None
        self.stats = {"matched": 0, "skipped": 0}

    # ── 좌표 ──
    def _px(self, xy: np.ndarray) -> np.ndarray:
        return (xy - self.origin) / self.res

    def _endpoints(self, s: Scan) -> np.ndarray:
        """로봇 기준 끝점 (N, 2) — 반사 있고 max_range 이내, beam_step마다."""
        r = s.ranges[:: self.beam_step]
        a = s.angles[:: self.beam_step]
        ok = (r > 0.3) & (r < self.max_range)
        return np.stack([np.cos(a[ok]) * r[ok], np.sin(a[ok]) * r[ok]], axis=-1)

    # ── likelihood field ──
    def _build_field(self, center: np.ndarray) -> None:
        half = int(self.window / self.res)
        c = self._px(center).astype(int)
        c0 = np.clip(c - half, 0, [self.w, self.h])
        c1 = np.clip(c + half, 0, [self.w, self.h])
        crop = self.hits[c0[1]:c1[1], c0[0]:c1[0]]
        free = np.where(crop > 0, 0, 255).astype(np.uint8)
        dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * self.res          # m
        self._field = np.exp(-0.5 * (dist / self.sigma) ** 2).astype(np.float32)
        self._field_org = c0
        self._field_center = center.copy()
        self._field_age = 0

    def _score(self, pts_world: np.ndarray) -> np.ndarray:
        """pts_world (..., N, 2) → 후보별 평균 likelihood (...)."""
        p = self._px(pts_world) - self._field_org
        ix = np.floor(p[..., 0]).astype(np.int64)
        iy = np.floor(p[..., 1]).astype(np.int64)
        fh, fw = self._field.shape
        ok = (ix >= 0) & (ix < fw) & (iy >= 0) & (iy < fh)
        v = np.where(ok, self._field[np.clip(iy, 0, fh - 1), np.clip(ix, 0, fw - 1)], 0.0)
        return v.mean(axis=-1)

    def _search(self, pts: np.ndarray, pred: np.ndarray, rxy: float, sxy: float, rth: float, sth: float):
        offs = np.arange(-rxy, rxy + 1e-9, sxy)
        ths = np.arange(-rth, rth + 1e-12, sth)
        best, best_pose = -1.0, pred
        for dth in ths:
            th = pred[2] + dth
            c, s = np.cos(th), np.sin(th)
            rot = pts @ np.array([[c, s], [-s, c]])                       # (N, 2) 회전
            base = rot + pred[:2]
            DX, DY = np.meshgrid(offs, offs, indexing="ij")
            cand = base[None, None] + np.stack([DX, DY], axis=-1)[:, :, None, :]   # (k, k, N, 2)
            sc = self._score(cand)
            sc = sc - self.odom_weight * ((DX ** 2 + DY ** 2) / 0.1 + (dth / np.radians(2)) ** 2)  # 예측에서 멀수록 조금 감점
            i, j = np.unravel_index(np.argmax(sc), sc.shape)
            if sc[i, j] > best:
                best, best_pose = float(sc[i, j]), np.array([pred[0] + offs[i], pred[1] + offs[j], wrap(th)])
        return best, best_pose

    # ── 한 스캔 처리 ──
    def update(self, s: Scan) -> np.ndarray:
        if self.pose is None:                    # 시작 위치는 주행 기록과 같음 (지도 원점을 정하는 기준)
            self.pose = s.odom.copy()
        else:
            self.pose = compose(self.pose, relative(self._odom_prev, s.odom))
        self._odom_prev = s.odom.copy()
        pts = self._endpoints(s)

        if self.n_points >= self.min_points and len(pts) >= 20:
            if (self._field is None or self._field_age >= 10 or
                    np.hypot(*(self.pose[:2] - self._field_center)) > self.window * 0.25):
                self._build_field(self.pose[:2])
            pred = self.pose
            c, si = np.cos(pred[2]), np.sin(pred[2])
            pred_score = float(self._score((pts @ np.array([[c, si], [-si, c]]) + pred[:2])[None])[0])
            sc, p1 = self._search(pts, pred, self.search_xy, 0.1, self.search_th, np.radians(1.0))
            sc, p2 = self._search(pts, p1, 0.1, 0.025, np.radians(1.0), np.radians(0.25))
            if sc >= self.min_score and sc >= pred_score + self.min_gain:
                self.last = MatchInfo(True, sc, pred_score, relative(pred, p2))
                self.pose = p2
                self.stats["matched"] += 1
            else:
                self.last = MatchInfo(False, sc, pred_score, np.zeros(3))
                self.stats["skipped"] += 1
            self._field_age += 1

        self._add(pts, self.pose)
        return self.pose.copy()

    def _add(self, pts: np.ndarray, pose: np.ndarray) -> None:
        c, s = np.cos(pose[2]), np.sin(pose[2])
        w = pts @ np.array([[c, s], [-s, c]]) + pose[:2]
        p = np.floor(self._px(w)).astype(np.int64)
        ok = (p[:, 0] >= 0) & (p[:, 0] < self.w) & (p[:, 1] >= 0) & (p[:, 1] < self.h)
        p = p[ok]
        before = int((self.hits[p[:, 1], p[:, 0]] == 0).sum())
        np.add.at(self.hits, (p[:, 1], p[:, 0]), 1)       # uint8: 255를 넘기 전에 아래에서 포화
        self.hits[p[:, 1], p[:, 0]] = np.minimum(self.hits[p[:, 1], p[:, 0]], 200)   # 건드린 칸만 (전체 격자를 매번 훑지 않음)
        self.n_points += before

    def rebuild(self, groups) -> None:
        """(끝점, 위치) 목록으로 장애물 점 지도를 처음부터 다시 쌓는다 (루프 클로저 뒤). 스캔마다 쌓는 것과 결과가 같고 훨씬 빠름."""
        flat = []
        for pts, pose in groups:
            c, s = np.cos(pose[2]), np.sin(pose[2])
            p = np.floor(self._px(pts @ np.array([[c, s], [-s, c]]) + pose[:2])).astype(np.int64)
            ok = (p[:, 0] >= 0) & (p[:, 0] < self.w) & (p[:, 1] >= 0) & (p[:, 1] < self.h)
            flat.append(p[ok, 1] * self.w + p[ok, 0])
        counts = np.bincount(np.concatenate(flat), minlength=self.w * self.h) if flat else np.zeros(self.w * self.h, int)
        self.hits = np.minimum(counts, 200).astype(np.uint8).reshape(self.h, self.w)
        self.n_points = int((self.hits > 0).sum())
        self._field = None
