"""YOLO 탐지 박스를 스캔 정합 지도 좌표의 조난자 위치로 바꾼다 (자율주행 다음 할 일 4번).

    박스 아래 중심 픽셀 → 카메라 광선 → 지면(높이 0)과 만나는 점 → 로봇 기준 (앞, 왼쪽)
    → 그 프레임을 찍은 순간의 스캔 정합 위치(스캔 사이는 보간)로 지도 좌표
    → 같은 사람의 관측끼리 군집으로 합침 (SurvivorMap)

Unity가 박스를 월드 광선으로 쏴 위치를 구하는 것과 달리 이 모듈은 Unity의 정답 충돌체를 쓰지 않는다:
카메라 시야각·장착 자세(FrameMeta)와 파이썬이 추정한 로봇 위치만 쓴다. 정답 조난자 위치(GtPeople)는 오차를 잴 때만 비교.
"""

from __future__ import annotations

import logging
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .sensors import Dets, FrameMeta, GtPeople, Scan
from .slam import compose, wrap

log = logging.getLogger("sar_vision.autonomy")


def ray_robot(meta: FrameMeta, px: float, py: float) -> np.ndarray:
    """화면 픽셀 → 로봇 좌표(X 앞, Y 왼쪽, Z 위)의 광선 방향 (정규화 안 함)."""
    t = np.tan(np.radians(meta.fov) / 2)
    xc = (2 * px / meta.w - 1) * t * (meta.w / meta.h)
    yc = (1 - 2 * py / meta.h) * t
    p, yw = np.radians(meta.pitch), np.radians(meta.yaw)
    F = np.array([np.cos(p) * np.cos(yw), np.cos(p) * np.sin(yw), -np.sin(p)])
    R = np.array([np.sin(yw), -np.cos(yw), 0.0])
    U = np.cross(R, F)
    return F + xc * R + yc * U


def lidar_range(scan: Scan, angle: float, half_width: float = np.radians(1.5), lo: float = 0.3) -> float | None:
    """로봇 기준 angle 방향 ±half_width 안의 가장 가까운 라이다 반사 거리 (없으면 None)."""
    d = (scan.angles - angle + np.pi) % (2 * np.pi) - np.pi
    r = scan.ranges[(np.abs(d) <= half_width) & (scan.ranges > lo)]
    return float(r.min()) if len(r) else None


def ground_point(meta: FrameMeta, px: float, py: float, ground_offset: float = 0.0) -> tuple[float, float, float] | None:
    """화면 픽셀 → 지면 위의 점의 로봇 기준 (앞, 왼쪽, 거리 m). 지평선 위를 보는 광선이면 None.

    ground_offset: 로봇 원점 높이(ry)에서 지면까지 아래로 내려간 거리 (m). 로봇 원점이 지면에서 떠 있으면 양수.
    """
    t = np.tan(np.radians(meta.fov) / 2)
    xc = (2 * px / meta.w - 1) * t * (meta.w / meta.h)          # 카메라 기준 오른쪽
    yc = (1 - 2 * py / meta.h) * t                               # 위쪽
    p, yw = np.radians(meta.pitch), np.radians(meta.yaw)
    # 로봇 좌표 (X 앞, Y 왼쪽, Z 위): 카메라 정면 F = 아래로 p 숙인 뒤 왼쪽으로 yw 돌림
    F = np.array([np.cos(p) * np.cos(yw), np.cos(p) * np.sin(yw), -np.sin(p)])
    R = np.array([np.sin(yw), -np.cos(yw), 0.0])                 # 카메라 오른쪽
    U = np.cross(R, F)                                           # 카메라 위쪽
    ray = F + xc * R + yc * U
    if ray[2] >= -1e-3:
        return None
    height = meta.cy - (meta.ry - ground_offset)                 # 카메라의 지면 위 높이
    s = height / -ray[2]
    x, y = meta.fwd + s * ray[0], meta.left + s * ray[1]
    return float(x), float(y), float(np.hypot(x, y))


@dataclass
class Cluster:
    x: float
    y: float
    n: int = 0
    w: float = 0.0
    conf_max: float = 0.0
    first_t: float = 0.0
    last_t: float = 0.0
    xs: list = field(default_factory=list)
    ys: list = field(default_factory=list)
    confs: list = field(default_factory=list)
    rngs: list = field(default_factory=list)
    ts: list = field(default_factory=list)
    fids: list = field(default_factory=list)
    strict: bool = False        # 확인했는데 사람으로 판정 못 한 자리: 관측만으로는 확정 안 함, 재확인 통과해야 확정 (SurvivorMap.reject·clear)
    rejects: int = 0            # 이 군집이 판정에 떨어진 횟수 (재확인 기준이 매번 두 배)
    cleared_t: float | None = None   # 재확인 통과 시각 (확정 시각)
    tri: bool = False           # 방향 교차로 찾고 판정을 통과한 자리: 바닥 관측 수와 관계없이 확정 (SurvivorMap.clear)


class SurvivorMap:
    """지도 좌표 관측을 같은 사람끼리 모은다 (가까운 군집에 합치고, 가중 평균 위치)."""

    def __init__(self, merge_radius: float = 2.5, reject_radius: float = 3.0, triangulate: bool = False):
        self.radius = merge_radius
        self.clusters: list[Cluster] = []
        self.rejected: list[np.ndarray] = []     # 다가가 확인했지만 사람이 아니었던 자리 (explore.py 확인 동작)
        self.reject_radius = reject_radius
        # 방향 교차: 하체가 가려 바닥에 투영 못 하는 박스(지평선 위)도 방향은 맞음 → 여러 자리에서 본 방향이 만나는 곳을 의심 위치로 (2026-12-28, 00_Sitting)
        self.triangulate = triangulate
        self.rays: list[tuple[float, float, float, float, float]] = []   # (t, x, y, 방향 rad, 신뢰도) 추정 위치 기준
        self._ray_n: dict[tuple[int, int, int], int] = {}     # (1 m 자리, 3° 방향)마다 본 횟수
        self._votes: list[tuple[float, float, float]] = []    # 3번 넘게 본 (x, y, 방향) — 자리·방향마다 한 표
        self._t_tri, self._tri_n = -math.inf, 0
        self.crossings: list[np.ndarray] = []                 # 찾은 교차 위치 (한 번 찾으면 유지)

    # ── 방향 교차 ──
    def add_ray(self, x: float, y: float, ang: float, conf: float, t: float) -> None:
        self.rays.append((t, x, y, ang, conf))
        key = (round(x), round(y), round(math.degrees(wrap(ang)) / 3))
        self._ray_n[key] = self._ray_n.get(key, 0) + 1
        if self._ray_n[key] == 3:                             # 한두 번 잡힌 방향은 오탐이 많아 안 씀
            self._votes.append((x, y, ang))
        if len(self._votes) > self._tri_n and t - self._t_tri >= 2.0:
            self._t_tri, self._tri_n = t, len(self._votes)
            for p in self._cross():
                if all(np.hypot(*(p - q)) > self.reject_radius for q in self.crossings):
                    self.crossings.append(p)
                    log.info("방향 교차로 의심 위치: (%.1f, %.1f)", *p)

    def _cross(self, min_deg: float = 20.0, min_views: int = 3, cell: float = 0.5, width: float = 0.6, max_range: float = 25.0) -> list[np.ndarray]:
        """서로 min_deg 넘게 벌어진 방향이 min_views 자리 이상에서 만나는 칸들. 값은 2026-12-28 녹화 9개로 정하고 안 쓴 녹화 9개로 확인 (9/9, 거짓 0)."""
        q = np.array(self._votes)
        if len(q) < min_views:
            return []
        P, A = q[:, :2], q[:, 2]
        lo, hi = np.floor(P.min(0) - max_range), np.ceil(P.max(0) + max_range)
        X, Y = np.meshgrid(np.arange(lo[0], hi[0], cell, dtype=np.float32) + cell / 2, np.arange(lo[1], hi[1], cell, dtype=np.float32) + cell / 2)
        hit = np.zeros((len(q), X.size), bool)
        for i, (x, y, a) in enumerate(q):
            dx, dy, c, s = X.ravel() - np.float32(x), Y.ravel() - np.float32(y), math.cos(a), math.sin(a)
            along = dx * c + dy * s
            hit[i] = (along > self.reject_radius) & (along < max_range) & (np.abs(dy * c - dx * s) < width)
        n = hit.sum(0, dtype=np.int32)
        out: list[np.ndarray] = []
        while len(out) < 12:
            for j in np.argsort(-n)[:200]:                    # 표가 많은 칸부터
                if n[j] < min_views:
                    return out
                k = hit[:, j]
                d = np.degrees(np.abs((A[k][:, None] - A[k][None] + np.pi) % (2 * np.pi) - np.pi))
                if np.minimum(d, 180 - d).max() >= min_deg and len(np.unique(np.round(P[k]), axis=0)) >= min_views:
                    out.append(np.array([X.ravel()[j], Y.ravel()[j]], float))
                    n -= hit[k].sum(0, dtype=np.int32)        # 쓴 방향은 빼고 다음 봉우리
                    hit[k] = False
                    break
            else:
                return out
        return out

    def _crossing_near(self, xy: np.ndarray) -> np.ndarray | None:
        p = min(self.crossings, key=lambda q: np.hypot(*(q - xy)), default=None)
        return p if p is not None and np.hypot(*(p - xy)) <= self.reject_radius else None

    def reject(self, xy: np.ndarray) -> int:
        """확인했는데 바라보는 동안 거의 안 잡힌 자리: 지우지 않고 확정 기준을 두 배로 올림 (확정됐으면 기준을 채울 때까지 취소).
        지우지 않는 이유: 2026-12-06 Unity에서 진짜 사람 2명이 바라보는 동안 0번 잡힘 (가림·자세) — '안 보임'은 '사람 아님'이 아님.
        돌려줌: 영향받은 군집 수."""
        xy = np.asarray(xy, float)
        self.rejected.append(xy.copy())
        n = 0
        for c in self.clusters:
            if np.hypot(c.x - xy[0], c.y - xy[1]) <= self.reject_radius:
                c.strict = True
                c.rejects += 1
                n += 1
        return n

    def clear(self, xy: np.ndarray, t: float) -> int:
        """재확인 통과: 그 자리 군집의 strict를 풀어 확정 기준을 되돌리고 거절 자리도 지움. 돌려줌: 풀린 군집 수."""
        xy = np.asarray(xy, float)
        r2 = self.reject_radius ** 2
        self.rejected = [q for q in self.rejected if ((q - xy) ** 2).sum() > r2]
        n = 0
        for c in self.clusters:
            if c.strict and (c.x - xy[0]) ** 2 + (c.y - xy[1]) ** 2 <= r2:
                c.strict, c.cleared_t = False, t
                n += 1
        p = self._crossing_near(xy)
        if p is not None and not any(np.hypot(c.x - p[0], c.y - p[1]) <= self.reject_radius for c in self.confirmed()):
            # 바닥 관측이 없는 자리라 군집을 만들어 확정. 무게를 크게 둬 나중에 섞이는 멀리서 본 바닥 관측에 안 끌려가게 함
            self.clusters.append(Cluster(float(p[0]), float(p[1]), n=1, w=1.0, conf_max=1.0, first_t=t, last_t=t, xs=[float(p[0])], ys=[float(p[1])],
                                         confs=[1.0], rngs=[2.0], ts=[t], fids=[-1], tri=True))
        return n

    def hits_since(self, xy: np.ndarray, t0: float, r: float = 3.0) -> int:
        """t0 이후 xy에서 r m 안에 들어온 관측 수 (확인 중 바라보는 동안 실제로 잡힌 횟수)."""
        n = 0
        for c in self.clusters:
            if np.hypot(c.x - xy[0], c.y - xy[1]) > r + self.radius + 1.0:
                continue
            for x, y, t in zip(c.xs, c.ys, c.ts):
                if t >= t0 and (x - xy[0]) ** 2 + (y - xy[1]) ** 2 <= r * r:
                    n += 1
        p = self._crossing_near(xy)
        if p is not None:                                     # 방향 교차로 찾은 자리는 바닥 투영이 안 되므로 교차 위치 쪽(10° 안)을 향한 박스도 셈
            for t, x, y, a, _ in reversed(self.rays):
                if t < t0:
                    break
                n += abs(wrap(math.atan2(p[1] - y, p[0] - x) - a)) <= math.radians(10)
        return n

    def add(self, x: float, y: float, conf: float, rng: float, t: float, fid: int = -1) -> None:
        w = conf * conf / max(rng, 2.0) ** 2                      # 가깝고 확실한 관측일수록 무겁게 (먼 곳은 위치 오차가 큼)
        best, bd = None, self.radius
        for c in self.clusters:
            d = float(np.hypot(c.x - x, c.y - y))
            if d < bd:
                best, bd = c, d
        if best is None:
            strict = any((x - q[0]) ** 2 + (y - q[1]) ** 2 <= self.reject_radius ** 2 for q in self.rejected)
            best = Cluster(x, y, first_t=t, strict=strict)
            self.clusters.append(best)
        best.x = (best.x * best.w + x * w) / (best.w + w) if best.w + w > 0 else x
        best.y = (best.y * best.w + y * w) / (best.w + w) if best.w + w > 0 else y
        best.w += w
        best.n += 1
        best.conf_max = max(best.conf_max, conf)
        best.last_t = t
        best.xs.append(x)
        best.ys.append(y)
        best.confs.append(conf)
        best.rngs.append(rng)
        best.ts.append(t)
        best.fids.append(fid)

    @staticmethod
    def need(c: Cluster, min_n: int) -> float:
        # 2026-12-21 s8: 판정에 떨어진(2.4번) 잔해가 지나가며 관측 두 배(80번)를 채워 거짓 확정 → strict는 관측 수로 확정 안 함
        return math.inf if c.strict else 1 if c.tri else min_n

    @staticmethod
    def recheck_n(c: Cluster, min_n: int) -> int:
        """strict 군집을 다시 확인할 관측 수: 2·min_n, 떨어질 때마다 두 배."""
        return 2 * min_n * 2 ** max(c.rejects - 1, 0)

    def confirmed(self, min_n: int = 40) -> list[Cluster]:
        return [c for c in self.clusters if c.n >= self.need(c, min_n)]

    def suspects(self, min_n: int = 40, min_obs: int = 8, min_conf: float = 0.6, sep: float = 4.0) -> tuple[np.ndarray, np.ndarray]:
        """(의심 위치, 확정 위치). 의심 = 관측 min_obs번 이상·최고 신뢰도 min_conf 이상이지만 아직 확정(min_n) 전이고,
        확정 군집에서 sep m 밖 (확정된 사람 주변의 흩어진 관측은 같은 사람). 탐색기가 다가가 확인할 대상 (explore.py).
        기준은 2026-12-06 Unity 녹화 1개로 정함: 주행 전체에서 의심 6개, 그중 정답 1개 (놓쳤던 사람)."""
        conf = np.array([[c.x, c.y] for c in self.confirmed(min_n)]).reshape(-1, 2)
        sus = []
        for c in self.clusters:
            if c.strict:                         # 판정에 떨어진 자리는 관측이 recheck_n까지 쌓여야 다시 의심 (재확인)
                ok = c.n >= self.recheck_n(c, min_n)
            else:
                ok = min_obs <= c.n < min_n and c.conf_max >= min_conf
            if ok:
                if not len(conf) or np.hypot(*(conf - [c.x, c.y]).T).min() > sep:
                    sus.append([c.x, c.y])
        for p in self.crossings:                 # 판정에 떨어진 자리는 다시 안 봄
            if all(np.hypot(*(p - q)) > self.reject_radius for q in self.rejected) and (not len(conf) or np.hypot(*(conf - p).T).min() > sep):
                sus.append(p)
        return np.array(sus).reshape(-1, 2), conf

    def found_events(self, min_n: int = 40) -> list[tuple[float, float, float]]:
        """군집이 확정된 순간 (관측 min_n번째 시각, 그때까지의 가중 평균 위치). 시간 순.
        그 순간 보고했을 위치라서, 나중에 관측이 쌓여 군집 위치가 옮겨 간 것은 반영하지 않는다."""
        out = []
        for c in self.confirmed(min_n):
            k = self.need(c, min_n)
            t = float(c.ts[k - 1]) if c.cleared_t is None else max(float(c.ts[k - 1]), c.cleared_t)
            w = np.array(c.confs[:k]) ** 2 / np.maximum(np.array(c.rngs[:k]), 2.0) ** 2
            if w.sum() <= 0:
                continue
            out.append((t, float(w @ np.array(c.xs[:k]) / w.sum()), float(w @ np.array(c.ys[:k]) / w.sum())))
        return sorted(out)


class Locator:
    """프레임 메타·탐지·스캔 정합 위치를 짝지어 SurvivorMap을 채운다 (실시간 노드와 녹화 재생이 같은 코드)."""

    def __init__(self, min_conf: float = 0.35, max_range: float = 25.0, ground_offset: float = 0.0, anchor: str = "bottom",
                 border_margin: float = 0.0, min_range: float = 3.0, lidar_fallback: bool = False,
                 lidar_min_conf: float = 0.0, lidar_min_aspect: float = 0.0, triangulate: bool = False):
        self.min_conf, self.max_range, self.ground_offset, self.anchor = min_conf, max_range, ground_offset, anchor
        self.border_margin = border_margin     # 박스 아래가 화면 아래 끝에서 이 픽셀 안이면 버림 (가까워서 발이 잘린 박스는 지면 투영이 틀림)
        self.lidar_fallback = lidar_fallback   # 지면 투영이 안 되는 박스(지평선 위)는 박스 방향의 라이다 거리로 위치를 구함 (앉은 사람·높은 곳)
        self.lidar_min_conf, self.lidar_min_aspect = lidar_min_conf, lidar_min_aspect   # 라이다 보완은 이 신뢰도·세로/가로 비 이상인 박스에만
        self.min_range = min_range             # 이보다 가까운 관측은 버림 (m): 로봇이 3 m 안으로 지나가면 박스가 잘려 지면 투영이 틀어짐 (거짓 군집의 주원인)
        self.map = SurvivorMap(triangulate=triangulate)
        self.metas: dict[int, FrameMeta] = {}
        self._meta_order: deque[int] = deque()
        self.dets: dict[int, Dets] = {}
        self.history: deque[tuple[float, np.ndarray]] = deque(maxlen=60)       # (스캔 시각, 스캔 정합 위치)
        self.scans: deque[Scan] = deque(maxlen=60)
        self.gt: GtPeople | None = None
        self.stats = {"frames": 0, "observations": 0, "skipped_horizon": 0, "skipped_far": 0, "skipped_border": 0, "skipped_near": 0, "lidar_used": 0, "dropped": 0}

    def on_meta(self, m: FrameMeta) -> None:
        self.metas[m.id] = m
        self._meta_order.append(m.id)
        while len(self._meta_order) > 400:
            self.metas.pop(self._meta_order.popleft(), None)

    def on_dets(self, d: Dets) -> None:
        self.dets[d.id] = d

    def on_scan(self, s: Scan, slam_pose: np.ndarray) -> None:
        """스캔이 들어올 때마다 시각이 지난 프레임의 탐지를 지도 좌표로 바꾼다."""
        self.history.append((s.t, slam_pose.copy()))
        self.scans.append(s)
        for fid in list(self.dets):
            meta = self.metas.get(fid)
            if meta is None:
                if len(self.dets) > 200:                             # 메타가 영영 안 오는 탐지는 버림
                    self.dets.pop(fid)
                    self.stats["dropped"] += 1
                continue
            if meta.t > s.t:
                continue                                              # 아직 이 프레임 시각의 위치가 없음
            pose = self._pose_at(meta.t)
            d = self.dets.pop(fid)
            if pose is None:
                self.stats["dropped"] += 1
                continue
            self._observe(meta, d, pose, s.t)

    def _pose_at(self, t: float) -> np.ndarray | None:
        h = self.history
        if len(h) < 2 or t < h[0][0] - 0.5:
            return None
        prev = h[0]
        for cur in h:
            if cur[0] >= t:
                t0, p0 = prev
                t1, p1 = cur
                a = 0.0 if t1 <= t0 else float(np.clip((t - t0) / (t1 - t0), 0.0, 1.0))
                th = wrap(p0[2] + a * wrap(p1[2] - p0[2]))
                return np.array([p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]), th])
            prev = cur
        return h[-1][1]

    def _observe(self, meta: FrameMeta, d: Dets, pose: np.ndarray, t: float) -> None:
        self.stats["frames"] += 1
        for x1, y1, x2, y2, conf in d.boxes:
            if conf < self.min_conf:
                continue
            if self.border_margin > 0 and y2 >= meta.h - self.border_margin:
                self.stats["skipped_border"] += 1
                continue
            py = y2 if self.anchor == "bottom" else (y1 + y2) / 2
            g = ground_point(meta, (x1 + x2) / 2, py, self.ground_offset)
            if g is None:
                ok = (self.lidar_fallback and conf >= self.lidar_min_conf and (y2 - y1) >= self.lidar_min_aspect * max(x2 - x1, 1e-6))
                lg = self._lidar_point(meta, (x1 + x2) / 2, py) if ok else None
                if lg is None:
                    self.stats["skipped_horizon"] += 1
                    if self.map.triangulate:
                        r = ray_robot(meta, (x1 + x2) / 2, (y1 + y2) / 2)
                        self.map.add_ray(float(pose[0]), float(pose[1]), wrap(float(pose[2]) + math.atan2(r[1], r[0])), float(conf), t)
                    continue
                g = lg
                self.stats["lidar_used"] += 1
            if g[2] > self.max_range:
                self.stats["skipped_far"] += 1
                continue
            if g[2] < self.min_range:
                self.stats["skipped_near"] += 1
                continue
            m = compose(pose, np.array([g[0], g[1], 0.0]))
            self.map.add(float(m[0]), float(m[1]), float(conf), g[2], meta.t, meta.id)
            self.stats["observations"] += 1

    def _lidar_point(self, meta: FrameMeta, px: float, py: float) -> tuple[float, float, float] | None:
        """박스 방향의 라이다 거리로 로봇 기준 (앞, 왼쪽, 거리). 그 시각에 가장 가까운 스캔을 씀."""
        if not self.scans:
            return None
        sc = min(self.scans, key=lambda x: abs(x.t - meta.t))
        if abs(sc.t - meta.t) > 0.25:
            return None
        ray = ray_robot(meta, px, py)
        ang = float(np.arctan2(ray[1], ray[0]))
        r = lidar_range(sc, ang)
        if r is None or r > self.max_range:
            return None
        return r * np.cos(ang), r * np.sin(ang), r

    # ── 평가 (정답 조난자 위치와 비교) ──
    def evaluate(self, min_n: int = 40) -> dict | None:
        if self.gt is None or not len(self.gt.xy):
            return None
        cl = self.map.confirmed(min_n)
        out = {"clusters": len(cl), "people": len(self.gt.xy), "found": 0, "errors": [], "false": 0, "per_person": {}}
        for name, p in zip(self.gt.names, self.gt.xy):
            ds = [float(np.hypot(c.x - p[0], c.y - p[1])) for c in cl]
            best = min(ds) if ds else None
            out["per_person"][name] = None if best is None else round(best, 2)
            if best is not None and best <= 3.0:
                out["found"] += 1
                out["errors"].append(best)
        for c in cl:
            if min(float(np.hypot(c.x - p[0], c.y - p[1])) for p in self.gt.xy) > 3.0:
                out["false"] += 1
        # 발견 시각: 확정 순간의 위치가 3 m 안에 든 가장 이른 군집 (임무 지표, tools/eval_mission.py)
        ev = self.map.found_events(min_n)
        out["found_t"] = {}
        for name, p in zip(self.gt.names, self.gt.xy):
            ts = [t for t, x, y in ev if np.hypot(x - p[0], y - p[1]) <= 3.0]
            out["found_t"][name] = min(ts) if ts else None
        out["false_t"] = [t for t, x, y in ev if min(float(np.hypot(x - p[0], y - p[1])) for p in self.gt.xy) > 3.0]
        return out

    def summary(self, min_n: int = 40) -> str:
        r = self.evaluate(min_n)
        if r is None:
            return f"  조난자 위치: 관측 {self.stats['observations']}개, 군집 {len(self.map.confirmed(min_n))}개 (정답 위치 없음)"
        e = np.array(r["errors"]) if r["errors"] else np.array([0.0])
        return (f"  조난자 위치: 관측 {self.stats['observations']}개, 군집 {r['clusters']}개 → 정답 {r['people']}명 중 {r['found']}명 찾음 "
                f"(위치 오차 평균 {e.mean():.2f} m, 최대 {e.max():.2f} m), 정답 없는 군집 {r['false']}개")
