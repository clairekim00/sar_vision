"""루프 클로저: 키프레임 + 포즈 그래프 (스캔 정합이 만든 위치 오차가 돌아왔을 때 한 번에 풀어 줌).

    1) 키프레임: 1.5 m 이동하거나 25° 돌 때마다 스캔·위치를 저장하고, 앞 키프레임과 '연속 엣지'(그때의 상대 위치)로 연결
    2) 루프 감지: 새 키프레임이 경로상 멀리(>= min_path m) 떨어진 옛 키프레임 근처(radius m)에 있으면,
       옛 키프레임 주변 몇 개를 합친 부분 지도에 현재 스캔을 넓게(±2 m, ±15°) 정합해 본다
    3) 점수가 충분하면 '루프 엣지'를 추가하고 포즈 그래프를 최적화(Gauss-Newton, SE2) → 모든 키프레임 위치 보정
    4) 스캔 정합 지도(hits)를 보정된 위치로 다시 쌓고, 점유 격자는 MappingSession이 다시 만든다

정답 위치는 알고리즘에 쓰지 않는다 (Keyframe.gt는 평가 전용).
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from .sensors import Scan
from .slam import ScanMatcher, compose, relative, wrap

log = logging.getLogger("sar_vision.autonomy")


@dataclass
class Keyframe:
    idx: int
    pose: np.ndarray              # (x, y, θ) — 최적화로 바뀜
    pts: np.ndarray               # (N, 2) 로봇 기준 끝점
    scan: Scan
    path: float                   # 이 키프레임까지 주행 거리 (경로 길이, 위치 추정 기준)
    extra: list = field(default_factory=list)   # 이 키프레임 뒤 ~ 다음 키프레임 전 스캔: (끝점, 키프레임 기준 상대 위치)


@dataclass
class Edge:
    i: int
    j: int
    z: np.ndarray                 # 측정: i 기준 j의 상대 위치 (x, y, θ)
    sigma: np.ndarray             # (σxy, σθ)
    loop: bool = False


@dataclass
class LoopInfo:
    i: int
    j: int
    score: float
    pred_score: float
    shift: float                  # 예측 위치에서 정합 위치까지 이동 m


@dataclass
class LoopParams:
    key_dist: float = 1.5
    key_angle: float = np.radians(25.0)
    min_path: float = 30.0        # 이 경로 길이 이상 떨어진 키프레임만 루프 후보
    min_gap: int = 12             # 키프레임 번호 차이
    radius: float = 6.0           # 현재 추정 위치 기준 후보 거리
    sub_span: int = 3             # 후보 앞뒤로 합칠 키프레임 수
    search_xy: float = 2.0
    search_th: float = np.radians(15.0)
    min_score: float = 0.70
    min_gain: float = 0.08        # 예측 위치보다 이만큼 이상 좋아야 함
    max_try: int = 2              # 키프레임마다 시도할 후보 수
    retry_dist: float = 8.0       # 루프를 찾은 뒤 이만큼 주행하기 전에는 다시 찾지 않음
    seq_sigma: tuple[float, float] = (0.06, 0.02)
    loop_sigma: tuple[float, float] = (0.15, 0.04)
    huber: float = 3.0


class LoopCloser:
    def __init__(self, matcher: ScanMatcher, params: LoopParams | None = None):
        self.m = matcher
        self.p = params or LoopParams()
        self.kfs: list[Keyframe] = []
        self.edges: list[Edge] = []
        self.loops: list[LoopInfo] = []
        self.just_closed = False
        self._last_loop_path = -1e9
        self._path = 0.0
        self._last_pose: np.ndarray | None = None
        self.stats = {"tries": 0, "accepted": 0, "rejected": 0}

    # ── 한 스캔 뒤에 호출 (matcher.update 다음) ──
    def step(self, s: Scan) -> None:
        self.just_closed = False
        pose = self.m.pose
        if self._last_pose is not None:
            self._path += float(np.hypot(*(pose[:2] - self._last_pose[:2])))
        self._last_pose = pose.copy()
        pts = self.m._endpoints(s)
        if len(pts) < 20:
            return
        if self.kfs:
            last = self.kfs[-1].pose
            moved = float(np.hypot(*(pose[:2] - last[:2])))
            turned = abs(float(wrap(pose[2] - last[2])))
            if moved < self.p.key_dist and turned < self.p.key_angle:
                # 키프레임이 아닌 스캔도 점은 보관 (보정 뒤 정합 지도를 촘촘하게 다시 쌓기 위해)
                self.kfs[-1].extra.append((pts, relative(last, pose)))
                return
        kf = Keyframe(len(self.kfs), pose.copy(), pts, s, self._path)
        if self.kfs:
            self.edges.append(Edge(kf.idx - 1, kf.idx, relative(self.kfs[-1].pose, kf.pose), np.array(self.p.seq_sigma)))
        self.kfs.append(kf)
        self._detect(kf)

    # ── 루프 감지 ──
    def _detect(self, kf: Keyframe) -> None:
        p = self.p
        if kf.path - self._last_loop_path < p.retry_dist or kf.idx < p.min_gap:
            return
        cands = [k for k in self.kfs[: kf.idx - p.min_gap + 1]
                 if kf.path - k.path >= p.min_path and np.hypot(*(k.pose[:2] - kf.pose[:2])) <= p.radius]
        if not cands:
            return
        cands.sort(key=lambda k: np.hypot(*(k.pose[:2] - kf.pose[:2])))
        for c in cands[: p.max_try]:
            self.stats["tries"] += 1
            res = self._match(kf, c)
            if res is None:
                self.stats["rejected"] += 1
                continue
            z, info = res
            self.edges.append(Edge(c.idx, kf.idx, z, np.array(p.loop_sigma), loop=True))
            self.loops.append(info)
            self.stats["accepted"] += 1
            self._last_loop_path = kf.path
            self.optimize()
            self.just_closed = True
            log.info("루프 클로저: 키프레임 %d ↔ %d, 점수 %.2f (예측 %.2f), 이동 %.2f m", kf.idx, c.idx,
                     info.score, info.pred_score, info.shift)
            return

    def _match(self, kf: Keyframe, c: Keyframe):
        p = self.p
        lo, hi = max(0, c.idx - p.sub_span), min(len(self.kfs) - 1, c.idx + p.sub_span)
        world = []
        for k in self.kfs[lo:hi + 1]:
            cs, sn = np.cos(k.pose[2]), np.sin(k.pose[2])
            world.append(k.pts @ np.array([[cs, sn], [-sn, cs]]) + k.pose[:2])
        sub = np.concatenate(world)
        pred = kf.pose.copy()
        half = 26.0
        tm = ScanMatcher(pred[:2] - half, (2 * half, 2 * half), window=half, odom_weight=0.002,
                         search_xy=p.search_xy, search_th=p.search_th)
        ij = np.floor((sub - tm.origin) / tm.res).astype(np.int64)
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < tm.w) & (ij[:, 1] >= 0) & (ij[:, 1] < tm.h)
        if ok.sum() < 200:
            return None
        np.add.at(tm.hits, (ij[ok, 1], ij[ok, 0]), 1)
        tm._build_field(pred[:2])
        pts = kf.pts
        cs, sn = np.cos(pred[2]), np.sin(pred[2])
        pred_score = float(tm._score((pts @ np.array([[cs, sn], [-sn, cs]]) + pred[:2])[None])[0])
        sc, p1 = tm._search(pts, pred, p.search_xy, 0.2, p.search_th, np.radians(3.0))
        sc, p2 = tm._search(pts, p1, 0.2, 0.05, np.radians(3.0), np.radians(0.5))
        if sc < p.min_score or sc < pred_score + p.min_gain:
            return None
        shift = float(np.hypot(*(p2[:2] - pred[:2])))
        return relative(c.pose, p2), LoopInfo(kf.idx, c.idx, sc, pred_score, shift)

    # ── 포즈 그래프 최적화 (Gauss-Newton, SE2, 엣지 전체를 numpy로 한 번에) ──
    def optimize(self, iters: int = 8) -> None:
        n = len(self.kfs)
        x = np.array([k.pose for k in self.kfs])
        ei = np.array([e.i for e in self.edges])
        ej = np.array([e.j for e in self.edges])
        z = np.array([e.z for e in self.edges])
        sig = np.array([e.sigma for e in self.edges])
        is_loop = np.array([e.loop for e in self.edges])
        w0 = np.stack([1 / sig[:, 0] ** 2, 1 / sig[:, 0] ** 2, 1 / sig[:, 1] ** 2], axis=1)      # (E, 3)
        E = len(self.edges)
        u3 = np.arange(3)
        for _ in range(iters):
            xi, xj = x[ei], x[ej]
            c, s = np.cos(xi[:, 2]), np.sin(xi[:, 2])
            dx, dy = xj[:, 0] - xi[:, 0], xj[:, 1] - xi[:, 1]
            r = np.stack([c * dx + s * dy, -s * dx + c * dy, xj[:, 2] - xi[:, 2]], axis=1) - z
            r[:, 2] = (r[:, 2] + np.pi) % (2 * np.pi) - np.pi
            zero = np.zeros(E)
            Ji = np.stack([np.stack([-c, -s, -s * dx + c * dy], 1), np.stack([s, -c, -c * dx - s * dy], 1),
                           np.stack([zero, zero, -np.ones(E)], 1)], axis=1)              # (E, 3, 3)
            Jj = np.stack([np.stack([c, s, zero], 1), np.stack([-s, c, zero], 1),
                           np.stack([zero, zero, np.ones(E)], 1)], axis=1)
            w = w0.copy()
            mah = np.sqrt((w0 * r * r).sum(axis=1))                                       # Huber (루프 엣지만)
            scale = np.where(is_loop & (mah > self.p.huber), self.p.huber / np.maximum(mah, 1e-9), 1.0)
            w = w * scale[:, None]
            Hii = np.einsum("eab,ea,eac->ebc", Ji, w, Ji)
            Hij = np.einsum("eab,ea,eac->ebc", Ji, w, Jj)
            Hjj = np.einsum("eab,ea,eac->ebc", Jj, w, Jj)
            bi = np.einsum("eab,ea,ea->eb", Ji, w, r)
            bj = np.einsum("eab,ea,ea->eb", Jj, w, r)
            b = np.zeros(3 * n)
            np.add.at(b, (3 * ei[:, None] + u3), bi)
            np.add.at(b, (3 * ej[:, None] + u3), bj)
            rows, cols, vals = [], [], []
            for a_idx, b_idx, blk in ((ei, ei, Hii), (ei, ej, Hij), (ej, ei, Hij.transpose(0, 2, 1)), (ej, ej, Hjj)):
                rows.append((3 * a_idx[:, None, None] + u3[None, :, None] + 0 * u3[None, None, :]).ravel())
                cols.append((3 * b_idx[:, None, None] + u3[None, None, :] + 0 * u3[None, :, None]).ravel())
                vals.append(blk.ravel())
            rows.append(u3)                                   # 첫 키프레임 고정
            cols.append(u3)
            vals.append(np.full(3, 1e8))
            H = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * n, 3 * n)).tocsc()
            dxs = spsolve(H, -b).reshape(n, 3)
            x = x + dxs
            x[:, 2] = (x[:, 2] + np.pi) % (2 * np.pi) - np.pi
            if np.abs(dxs).max() < 1e-4:
                break
        for k, xn in zip(self.kfs, x):
            k.pose = xn.copy()
        # 현재 위치는 마지막 키프레임, 스캔 정합 지도는 보정된 위치로 다시 쌓음
        self.m.pose = self.kfs[-1].pose.copy()
        self._last_pose = self.m.pose.copy()
        groups = []
        for k in self.kfs:
            groups.append((k.pts, k.pose))
            groups.extend((pts, compose(k.pose, rel)) for pts, rel in k.extra)
        self.m.rebuild(groups)
