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

from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from .grid import OccupancyGrid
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
                 min_score: float = 0.25, min_gain: float = 0.01,
                 degen_delta: float = 0.0, degen_spread: float = 0.08,
                 rot_limit: float = 0.0, rot_quiet: float = 1.0, dyn_cell: float = 0.0,
                 field_every: int = 10, move_win: float = 0.0):
        self.origin = np.asarray(origin, float)
        self.res = res
        self.w = int(np.ceil(size_m[0] / res))
        self.h = int(np.ceil(size_m[1] / res))
        self.hits = np.zeros((self.h, self.w), np.uint8)        # 장애물로 관측된 횟수 (포화 255)
        self.window, self.sigma, self.max_range, self.beam_step = window, sigma, max_range, beam_step
        self.min_points, self.search_xy, self.search_th = min_points, search_xy, search_th
        self.odom_weight, self.min_score = odom_weight, min_score
        self.min_gain = min_gain            # 예측 위치보다 점수가 이만큼 이상 좋아야 보정 (특징 적은 곳에서 조금씩 흘러가지 않게)
        self.degen_delta = degen_delta      # > 0이면 평평한 방향 보정을 막음 (0 = 끔)
        self.degen_spread = degen_spread
        self.rot_limit, self.rot_quiet = rot_limit, rot_quiet   # > 0이면 이어진 회전 보정의 합(rad)을 제한, rot_quiet초 동안 보정이 없으면 다시 0부터 (0 = 끔)
        self._rot_sum, self._rot_t = 0.0, -np.inf
        # > 0이면 움직이는 점(빔이 지나가 확실히 빈 칸에 새로 찍힌 점)을 정합·장애물 점 지도에서 뺌, 값 = 빈 칸 격자 크기 m (0 = 끔)
        self.free = OccupancyGrid(origin, size_m, dyn_cell) if dyn_cell > 0 else None
        # > 0이면 움직이는 물체의 점만 정합·장애물 점 지도에서 뺌 (_moved), 값 = 몇 초 전 스캔과 비교할지 (0 = 끔). dyn_cell과 달리 서 있는 차는 남김
        self.move_win = move_win
        self._recent: deque = deque()       # (_track 위치, 스캔), 오래된 것부터
        self._track = np.zeros(3)           # 스캔마다의 이동을 정합 보정까지 넣어 이은 위치 (루프 클로저의 점프는 빼고). 예측만 이으면 바퀴가 헛돌 때 벽까지 움직인 것으로 보임
        self.last_pts: np.ndarray | None = None                   # 이번 스캔에서 지도에 쌓은 끝점 (로봇 기준) — 루프 클로저가 같은 점을 씀
        self.start_pose: np.ndarray | None = None   # 지도 기준 시작 위치 (None = 첫 주행 기록 위치). 시뮬에서 세계 좌표와 맞추려고 쓰며 정합에는 쓰지 않음
        self.pose: np.ndarray | None = None
        self._odom_prev: np.ndarray | None = None
        self._field: np.ndarray | None = None
        self._field_org = np.zeros(2, int)                        # 잘라 낸 field의 (col, row) 시작
        self._field_center = np.zeros(2)
        self._field_age = 0
        self.field_every = field_every      # 스캔 몇 번마다 field를 다시 만들지. 크면 새로 보인 벽이 늦게 들어와 둥근 벽을 돌 때 스캔이 옛 벽 위로 미끄러짐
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

    def _moving(self, pts: np.ndarray, pose: np.ndarray) -> np.ndarray:
        """확실히 빈 칸에 찍힌 끝점 (True = 뺌). 장애물 옆 칸은 봐줌: 위치 오차로 벽 점이 옆 칸에 찍혀도 벽은 정합에 써야 함."""
        g = self.free
        c, s = np.cos(pose[2]), np.sin(pose[2])
        q = g.to_cell(pts @ np.array([[c, s], [-s, c]]) + pose[:2])
        x, y = np.clip(q[:, 0], 1, g.w - 2), np.clip(q[:, 1], 1, g.h - 2)
        own = g.logodds[y, x] <= g.settled_free
        near = np.max([g.logodds[y + j, x + i] for i in (-1, 0, 1) for j in (-1, 0, 1)], axis=0)
        return own & (near <= 0)

    def _on_map(self, pts: np.ndarray, n: int = 10) -> np.ndarray:
        """예측 위치에서 장애물로 n번 이상 찍힌 칸(옆 칸 포함) 위의 끝점."""
        c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
        p = np.floor(self._px(pts @ np.array([[c, s], [-s, c]]) + self.pose[:2])).astype(int)
        x, y = np.clip(p[:, 0], 1, self.w - 2), np.clip(p[:, 1], 1, self.h - 2)
        return np.max([self.hits[y + j, x + i] for i in (-1, 0, 1) for j in (-1, 0, 1)], axis=0) >= n

    def _moved(self, s: Scan, pts: np.ndarray, now: np.ndarray, age: float, margin: float = 0.3, share: float = 0.25) -> np.ndarray:
        """움직이는 물체의 끝점 (True = 뺌, now = _track의 이번 예측): age초 전 스캔의 빔이 margin m 넘게 뚫고 지나간 자리에 찍힌 점이 share 넘는 덩어리.
        shortcut: 로봇에게서 멀어지는 물체는 못 잡음 (새 자리가 전에는 물체 뒤에 가려져 있었음), 그런 틀어짐이 보이면 덩어리 추적으로 바꾸기."""
        out = np.zeros(len(pts), bool)
        then, old = next((e for e in reversed(self._recent) if s.t - e[1].t >= age), (None, None))
        if old is not None and len(pts):
            d = relative(then, now)
            c, si = np.cos(d[2]), np.sin(d[2])
            q = pts @ np.array([[c, si], [-si, c]]) + d[:2]                       # 옛 스캔의 로봇 기준
            seen = np.where(old.ranges > 0, old.ranges, old.range_max)            # 반사 없음 = 끝까지 비었음
            seen = np.minimum(seen, np.minimum(np.roll(seen, 1), np.roll(seen, -1)))   # 옆 빔도 지나가야 함 (비스듬한 벽·모서리)
            k = np.rint((np.arctan2(q[:, 1], q[:, 0]) - old.angle_min) / old.angle_inc).astype(int) % round(2 * np.pi / old.angle_inc)
            new = np.hypot(q[:, 0], q[:, 1]) + margin < np.where(k < len(seen), seen[np.minimum(k, len(seen) - 1)], 0.0)
            # 빔 순서로 이어진 점을 한 덩어리로: 간격 0.7 m, 먼 곳은 빔 간격에 맞춰 넓게
            gap = np.maximum(0.7, 2.5 * self.beam_step * s.angle_inc * np.hypot(pts[:, 0], pts[:, 1]))
            cut = np.hypot(*(pts - np.roll(pts, 1, axis=0)).T) > gap
            lab = np.cumsum(cut)
            if not cut[0]:
                lab[lab == lab[-1]] = lab[0]                                      # 한 바퀴의 처음과 끝이 같은 덩어리
            n = np.maximum(np.bincount(lab), 1)
            # 이미 지도에 있고 차보다 긴(8 m) 덩어리는 벽: 옛 빔이 지나친 것으로 보여도 남김 (074929 88초, 18 m 벽). 길이를 안 보면 섰다 가는 차까지 남겨 틀어짐
            lo, hi = np.full((2, len(n), 2), [[[np.inf]], [[-np.inf]]])
            np.minimum.at(lo, lab, pts)
            np.maximum.at(hi, lab, pts)
            wall = (np.bincount(lab, self._on_map(pts)) / n > 0.5) & (np.hypot(*(hi - lo).T) > 8.0)
            out = ((np.bincount(lab, new) / n > share) & ~wall)[lab]
        return out

    # ── likelihood field ──
    def _build_field(self, center: np.ndarray) -> None:
        half = int(self.window / self.res)
        c = self._px(center).astype(int)
        c0 = np.clip(c - half, 0, [self.w, self.h])
        c1 = np.clip(c + half, 0, [self.w, self.h])
        crop = self.hits[c0[1]:c1[1], c0[0]:c1[0]]
        if crop.size == 0:                       # 추정 위치가 지도 밖으로 멀리 틀어짐: 점수 0 → 정합을 건너뛰고 예측을 믿음 (예외로 죽지 않게)
            crop = np.zeros((1, 1), np.uint8)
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

    def _search(self, pts: np.ndarray, pred: np.ndarray, rxy: float, sxy: float, rth: float, sth: float,
                with_surface: bool = False):
        offs = np.arange(-rxy, rxy + 1e-9, sxy)
        ths = np.arange(-rth, rth + 1e-12, sth)
        best, best_pose, surf = -1.0, pred, None
        for dth in ths:
            th = pred[2] + dth
            c, s = np.cos(th), np.sin(th)
            rot = pts @ np.array([[c, s], [-s, c]])                       # (N, 2) 회전
            base = rot + pred[:2]
            DX, DY = np.meshgrid(offs, offs, indexing="ij")
            cand = base[None, None] + np.stack([DX, DY], axis=-1)[:, :, None, :]   # (k, k, N, 2)
            raw = self._score(cand)
            sc = raw - self.odom_weight * ((DX ** 2 + DY ** 2) / 0.1 + (dth / np.radians(2)) ** 2)  # 예측에서 멀수록 조금 감점
            i, j = np.unravel_index(np.argmax(sc), sc.shape)
            if sc[i, j] > best:
                best, best_pose, surf = float(sc[i, j]), np.array([pred[0] + offs[i], pred[1] + offs[j], wrap(th)]), raw
        return (best, best_pose, (offs, surf)) if with_surface else (best, best_pose)

    def _weak_axis(self, offs: np.ndarray, surf: np.ndarray) -> np.ndarray | None:
        """최적점 근처(점수 차 ≤ degen_delta)에서 위치가 퍼진 방향 = 점수가 평평한 방향 (복도·벽을 따라 달릴 때).
        퍼짐이 degen_spread m 이상이면 그 방향의 단위벡터, 아니면 None."""
        mask = surf >= surf.max() - self.degen_delta
        if mask.sum() < 3:
            return None
        ii, jj = np.nonzero(mask)
        pts = np.stack([offs[ii], offs[jj]], axis=1)
        pts = pts - pts.mean(axis=0)
        w, v = np.linalg.eigh(pts.T @ pts / len(pts))
        return v[:, 1] if np.sqrt(w[1]) >= self.degen_spread else None

    # ── 한 스캔 처리 ──
    def update(self, s: Scan, prior: np.ndarray | None = None) -> np.ndarray:
        """prior: 예측 위치를 밖에서 줌 (EKF). None이면 주행 기록 차이로 예측."""
        before = self.pose
        if self.pose is None:                    # 시작 위치는 주행 기록과 같음 (지도 원점을 정하는 기준)
            self.pose = (s.odom if self.start_pose is None else self.start_pose).copy()
        elif prior is not None:
            self.pose = np.array(prior, float)
        else:
            self.pose = compose(self.pose, relative(self._odom_prev, s.odom))
        self._odom_prev = s.odom.copy()
        self.last = None                         # 이번 스캔에서 정합을 안 했으면 None (지도 점이 아직 적음)
        pts = self._endpoints(s)
        every = pts
        if self.move_win > 0:
            # 지도는 move_win초, 정합은 4배(6초) 전과 비교: 섰다 가는 차가 멈춘 사이 정합에 들어왔다가 다시 출발하며 끌고 가지 않게
            now = self._track if before is None else compose(self._track, relative(before, self.pose))
            pts, every = pts[~self._moved(s, pts, now, 4 * self.move_win)], pts[~self._moved(s, pts, now, self.move_win)]
        if self.free is not None:
            pts = pts[~self._moving(pts, self.pose)]      # 큰 차가 시야를 덮어 20개도 안 남으면 아래에서 정합을 건너뛰고 예측을 믿음

        if self.n_points >= self.min_points and len(pts) >= 20:
            if (self._field is None or self._field_age >= self.field_every or
                    np.hypot(*(self.pose[:2] - self._field_center)) > self.window * 0.25):
                self._build_field(self.pose[:2])
            pred = self.pose
            c, si = np.cos(pred[2]), np.sin(pred[2])
            pred_score = float(self._score((pts @ np.array([[c, si], [-si, c]]) + pred[:2])[None])[0])
            sc, p1, (offs, surf) = self._search(pts, pred, self.search_xy, 0.1, self.search_th, np.radians(1.0), with_surface=True)
            sc, p2 = self._search(pts, p1, 0.1, 0.025, np.radians(1.0), np.radians(0.25))
            if self.degen_delta > 0:
                u = self._weak_axis(offs, surf)
                if u is not None:                           # 평평한 방향으로는 예측(주행 기록)을 믿고, 확실한 방향만 보정
                    d = p2[:2] - pred[:2]
                    p2 = np.array([*(pred[:2] + d - float(d @ u) * u), p2[2]])
                    self.stats["degenerate"] = self.stats.get("degenerate", 0) + 1
            if self.rot_limit > 0:
                if s.t - self._rot_t > self.rot_quiet:
                    self._rot_sum = 0.0
                dth = wrap(p2[2] - pred[2])
                if abs(self._rot_sum + dth) > self.rot_limit and dth * self._rot_sum >= 0:
                    # 틀린 정합은 1초 안에 같은 쪽으로 몰아서 돌림 (12-23 녹화): 방향은 예측(자이로)을 믿고 위치만 다시 찾음
                    _, p1 = self._search(pts, pred, self.search_xy, 0.1, 0.0, 1.0)
                    sc, p2 = self._search(pts, p1, 0.1, 0.025, 0.0, 1.0)
                    self.stats["rot_limited"] = self.stats.get("rot_limited", 0) + 1
            if sc >= self.min_score and sc >= pred_score + self.min_gain:
                dth = wrap(p2[2] - pred[2])
                if dth != 0.0:
                    self._rot_sum, self._rot_t = self._rot_sum + dth, s.t
                self.last = MatchInfo(True, sc, pred_score, relative(pred, p2))
                self.pose = p2
                self.stats["matched"] += 1
            else:
                self.last = MatchInfo(False, sc, pred_score, np.zeros(3))
                self.stats["skipped"] += 1
            self._field_age += 1

        if self.free is not None:
            every = every[~self._moving(every, self.pose)]
            self.free.integrate(s, self.pose)
        if self.move_win > 0:
            if before is not None:
                self._track = compose(self._track, relative(before, self.pose))
            self._recent.append((self._track, s))
            while s.t - self._recent[0][1].t > 4 * self.move_win + 1.0:
                self._recent.popleft()
        self.last_pts = every
        self._add(every, self.pose)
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
        if self.free is not None:       # shortcut: 빈 칸 격자는 비우고 새로 쌓음 (다시 본 칸부터 몇 스캔 뒤 동작), 루프 클로저가 잦아지면 키프레임으로 다시 만들기
            f = self.free
            self.free = OccupancyGrid(f.origin, (f.w * f.cell, f.h * f.cell), f.cell)
