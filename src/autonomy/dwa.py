"""지역 경로 계획: Dynamic Window Approach (DWA) + 움직이는 장애물 예측.

전역 경로(planner.py)의 앞쪽 lookahead 지점을 향해 가되, 매 스캔마다:
    1) 지금 속도에서 가속 한계로 갈 수 있는 (v, w) 후보를 격자로 뽑는다 (dynamic window).
    2) 후보마다 horizon초 동안 등속으로 굴려 궤적을 만든다.
    3) 궤적 위 로봇 차체(상자 half_len x half_wid)와
         - 이번 라이다 점(로봇 근처만) + 부딪힌 곳(라이다에 안 보이는 장애물)
         - 움직이는 물체 트랙의 '그 시각 예측 위치' (원)
       사이 거리를 잰다. 닿으면 후보 탈락.
    4) 남은 후보 점수 = 목표 쪽으로 가까워짐 + 끝 방향 + 여유 거리 + 속도 − 움직이는 물체 근접 벌점.
    5) 앞으로 갈 수 있는 후보가 없을 때 움직이는 물체가 다가오고 있으면 뒤로 물러남(양보), 아니면 정지(blocked).
정답 위치·지도는 쓰지 않는다.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from .control import Command, PathFollower
from .sensors import Scan
from .slam import wrap
from .tracker import Track


class DWAFollower(PathFollower):
    def __init__(self, v_max: float = 1.0, w_max: float = 1.2, acc_v: float = 2.0, acc_w: float = 3.0,
                 horizon: float = 2.0, dt: float = 0.2, window_dt: float = 0.5, nv: int = 6, nw: int = 13,
                 half_len: float = 0.72, half_wid: float = 0.5, margin: float = 0.12, sense: float = 4.0,
                 dyn_margin: float = 0.5, v_back: float = 0.4, hug_clear: float = 0.45,
                 no_idle: bool = False, eta_spread: float = 0.0, rot_pen: float = 0.0, **kw):
        super().__init__(v_max=v_max, w_max=w_max, **kw)
        self.acc_v, self.acc_w = acc_v, acc_w
        self.horizon, self.dt, self.window_dt = horizon, dt, window_dt
        self.nv, self.nw = nv, nw
        self.half_len, self.half_wid, self.margin = half_len, half_wid, margin
        self.sense, self.dyn_margin, self.v_back = sense, dyn_margin, v_back
        self.hug_clear = hug_clear
        # 궤도형(스키드 스티어) 설정 — 기본값은 기존 동작 (2026-12-07 이전)
        # no_idle: 경로가 있는데 정지(v≈0, w≈0)를 최선으로 고르지 않음. 정지밖에 없으면 막힘(blocked)으로 알려 Explorer가 다시 계획
        #          (12-07 sim2d floor-ekf seed 2: 벽 옆 여유 0.15 m에서 정지가 점수 최고 → 막힘 표시 없이 약 50초 서 있음)
        # eta_spread: 실제 회전 = 명령 × η (궤도 슬립). η ∈ {1−e, 1, 1+e}로 굴린 궤적 중 가장 나쁜 여유로 충돌 검사
        # rot_pen: 장애물 가까이(여유 < hug_clear×2)에서 큰 각속도 벌점 (제자리 회전이 슬립을 가장 크게 만듦)
        self.no_idle, self.eta_spread, self.rot_pen = no_idle, eta_spread, rot_pen
        self.guard_ttc, self.guard_T, self.guard_gap = 3.0, 4.0, 0.15   # 충돌 예측: 이 초 안에 부딪히면 개입, 피할 명령은 T초 앞까지 비교, 이 간격(m) 안이면 충돌
        self._guard_last = (0.0, 0.0, -1e9)          # 마지막으로 고른 피하는 명령 (v, w, 시각)
        self.v, self.w = 0.0, 0.0                    # 지난 명령 (= 지금 속도 추정)
        self.best_traj: np.ndarray | None = None     # 고른 궤적 (그림용, 월드 좌표)
        self.yielding = False
        self._rot_dir = 0.0
        self._t, self._t_flip = 0.0, -1e9
        self._force_dir, self._force_until = 0.0, -1.0     # 끼임 뒤 강제 회전 방향과 끝 시각 (on_wedge)
        # back_rot: 제자리 회전이 막혀 후진, back_block: 앞이 붙어 막혀 후진, turn_arc: 원호로 틀기, yield: 물체에 양보 후진
        self.stats = {"steps": 0, "no_path": 0, "yield": 0, "dyn_slow": 0, "back_rot": 0, "back_block": 0, "turn_arc": 0}

    def set_path(self, path) -> None:
        super().set_path(path)

    def on_wedge(self, hold: float = 3.0) -> None:
        """끼임 (Explorer가 감지): 방금 회전 방향이 라이다에 안 보이는 것에 막힘 → hold초(이 클래스의 스텝 시각) 동안 반대로만 돎.
        (2026-12-06 sim2d: 차체 옆 센서 사각의 낮은 잔해에 막힌 채 같은 방향 회전을 수백 초 반복)"""
        s = math.copysign(1.0, self.w) if abs(self.w) > 1e-3 else (self._rot_dir or 1.0)
        self._force_dir, self._force_until = -s, self._t + hold
        self._rot_dir, self._t_flip = -s, self._t

    # ── 궤적 ──
    def _rollout(self, pose: np.ndarray, vs: np.ndarray, ws: np.ndarray, T: float | None = None) -> np.ndarray:
        """(n,) v, w → (n, k, 3) 궤적 (첫 단계 = dt 뒤)."""
        k = int(round((T or self.horizon) / self.dt))
        t = self.dt * np.arange(1, k + 1)
        th = pose[2] + ws[:, None] * t[None]
        straight = np.abs(ws) < 1e-3
        wsafe = np.where(straight, 1.0, ws)
        x = np.where(straight[:, None], pose[0] + vs[:, None] * t * math.cos(pose[2]),
                     pose[0] + (vs / wsafe)[:, None] * (np.sin(th) - math.sin(pose[2])))
        y = np.where(straight[:, None], pose[1] + vs[:, None] * t * math.sin(pose[2]),
                     pose[1] - (vs / wsafe)[:, None] * (np.cos(th) - math.cos(pose[2])))
        return np.stack([x, y, th], -1)

    def _box_clearance(self, traj: np.ndarray, pts: np.ndarray) -> np.ndarray:
        """(n, k, 3) 궤적, (m, 2) 점 → (n, k) 차체 상자에서 가장 가까운 점까지 부호 있는 거리.
        점이 상자 안이면 음수 (파고든 깊이). 0으로 자르면 이미 닿은 상태(c0=0)에서 더 파고드는 회전도 '여유 0'으로 같아져
        충돌 기준 c0 - 0.02가 무엇이든 통과시킴 (2026-12-06 sim2d: 문틀에 닿은 채 벽 쪽 회전 반복, 끼임 44번)."""
        if len(pts) == 0:
            return np.full(traj.shape[:2], 99.0)
        d = pts[None, None] - traj[..., None, :2]                         # (n, k, m, 2)
        c, s = np.cos(traj[..., 2])[..., None], np.sin(traj[..., 2])[..., None]
        lx = d[..., 0] * c + d[..., 1] * s
        ly = -d[..., 0] * s + d[..., 1] * c
        ex = np.abs(lx) - self.half_len
        ey = np.abs(ly) - self.half_wid
        outside = np.hypot(np.maximum(ex, 0.0), np.maximum(ey, 0.0))
        inside = np.minimum(np.maximum(ex, ey), 0.0)                    # 상자 안: 가장 가까운 변까지 깊이 (음수)
        return (outside + inside).min(-1)

    def _dyn_clearance(self, traj: np.ndarray, tracks: list[Track]) -> np.ndarray:
        """움직이는 물체 예측 위치(원)까지 차체 중심 거리 − 반경들 → (n, k)."""
        if not tracks:
            return np.full(traj.shape[:2], 99.0)
        k = traj.shape[1]
        t = self.dt * np.arange(1, k + 1)
        out = np.full(traj.shape[:2], 99.0)
        body = math.hypot(self.half_len, self.half_wid) * 0.85
        for tr in tracks:
            p = tr.pos[None] + tr.vel[None] * t[:, None]                    # (k, 2)
            d = np.hypot(*(traj[..., :2] - p[None]).transpose(2, 0, 1)) - tr.radius - body
            out = np.minimum(out, d)
        return out

    def _obstacle_points(self, pose: np.ndarray, scan: Scan | None, extra: np.ndarray | None) -> np.ndarray:
        pts = [np.zeros((0, 2))]
        if scan is not None:
            r = scan.ranges
            ok = (r > 0.05) & (r < self.sense)
            a = pose[2] + scan.angles[ok]
            pts.append(pose[:2] + np.stack([np.cos(a), np.sin(a)], -1) * r[ok, None])
        if extra is not None and len(extra):
            e = extra[np.hypot(*(extra - pose[:2]).T) < self.sense]
            pts.append(e)
        return np.concatenate(pts)

    def step(self, pose: np.ndarray, scan: Scan | None, tracks: list[Track] | None = None,
             extra: np.ndarray | None = None) -> Command:
        self.stats["steps"] += 1
        self._t += 0.1                                  # 스캔 주기 (10 Hz) — 회전 방향 바꾸기 간격용
        self.best_traj = None
        self.yielding = False
        tracks = tracks or []
        if not self.path:
            return self._out(Command(0.0, 0.0, done=True))
        goal = self.path[-1]
        if np.hypot(*(goal - pose[:2])) < self.goal_tol:
            return self._out(Command(0.0, 0.0, done=True))
        tgt = self._target(pose)
        pts = self._obstacle_points(pose, scan, extra)

        # 후보 속도 (dynamic window, 제자리 회전 포함)
        v_lo = max(0.0, self.v - self.acc_v * self.window_dt)
        v_hi = min(self.v_max, self.v + self.acc_v * self.window_dt)
        w_lo = max(-self.w_max, self.w - self.acc_w * self.window_dt)
        w_hi = min(self.w_max, self.w + self.acc_w * self.window_dt)
        vs, ws = np.meshgrid(np.unique(np.r_[np.linspace(v_lo, v_hi, self.nv), 0.0]),
                             np.unique(np.r_[np.linspace(w_lo, w_hi, self.nw), 0.0]))
        vs, ws = vs.ravel(), ws.ravel()
        traj = self._rollout(pose, vs, ws)
        clear = self._box_clearance(traj, pts)
        if self.eta_spread > 0:                     # 슬립으로 덜·더 도는 경우의 여유도 봄 (점수용 궤적은 명목 η=1)
            for eta in (1.0 - self.eta_spread, 1.0 + self.eta_spread):
                clear = np.minimum(clear, self._box_clearance(self._rollout(pose, vs, ws * eta), pts))
        dclear = self._dyn_clearance(traj, tracks)
        # 멈출 수 있는 거리 안의 충돌만 치명적: 단계별 시간 t에서 이미 감속을 시작해도 못 피하는 구간
        k = traj.shape[1]
        t = self.dt * np.arange(1, k + 1)
        stop_t = vs / self.acc_v + 0.6                                     # 반응 지연 포함
        crit = t[None] <= np.maximum(stop_t[:, None], self.dt * 2)
        # 이미 margin보다 가까이 붙어 있으면(벽 옆) 지금보다 더 가까워지는 것만 막음
        c0 = float(self._box_clearance(pose[None, None], pts)[0, 0])
        thr = min(self.margin, c0 - 0.02)
        hit_static = ((clear < thr) & crit).any(1)
        hit_dyn = ((dclear < 0.0) & crit).any(1)
        ok = ~hit_static & ~hit_dyn
        # 제자리 회전도 차체가 돌다 닿으면 안 됨 (첫 단계만 봄)
        ok &= clear[:, 0] >= min(self.margin * 0.5, c0 - 0.02)
        forced = self._t < self._force_until
        if forced:                                  # 끼임 직후: 막혔던 방향 회전 후보는 뺌
            ok &= ~((np.sign(ws) == -self._force_dir) & (np.abs(ws) > 0.1))

        d0 = float(np.hypot(*(tgt - pose[:2])))
        end = traj[:, -1]
        progress = (d0 - np.hypot(*(tgt[None] - end[:, :2]).T)) / (self.v_max * self.horizon)
        head = np.abs(wrap(np.arctan2(tgt[1] - end[:, 1], tgt[0] - end[:, 0]) - end[:, 2])) / math.pi
        cmin = np.minimum(clear.min(1), 1.5) / 1.5
        dmin = dclear.min(1)
        dyn_pen = np.clip((self.dyn_margin + 1.0 - dmin) / (self.dyn_margin + 1.0), 0, 1)
        # 전역 경로에서 벗어난 정도 (끝점 ↔ 남은 경로 선분 최소 거리): 모서리를 질러 장애물 쪽으로 가지 않게
        off = self._path_dist(end[:, :2])
        # 벽에 바짝 붙어 달리지 않게: 여유가 hug_clear보다 작으면 큰 벌점 (붙어 달리면 차체 모서리가 걸려 돌 수 없음 —
        # 2026-12-03 Unity: 벽 옆 0.14 m로 달리다 회전이 막혀 뒤로 빠지기 666번)
        hug = np.clip((self.hug_clear - clear.min(1)) / self.hug_clear, 0, 1)
        score = (1.2 * progress + 0.8 * (1 - head) + 0.5 * cmin + 0.2 * vs / self.v_max - 1.0 * dyn_pen
                 - 0.4 * np.minimum(off, 2.0) - 1.0 * hug)
        if self.rot_pen > 0:
            near = np.clip((2 * self.hug_clear - clear.min(1)) / (2 * self.hug_clear), 0, 1)
            score = score - self.rot_pen * near * np.abs(ws) / self.w_max
        if self.no_idle:
            ok &= ~((vs < 0.05) & (np.abs(ws) < 0.1))

        alpha = wrap(math.atan2(tgt[1] - pose[1], tgt[0] - pose[0]) - pose[2])
        if abs(alpha) > self.rotate_in_place:
            # 방향 차이가 크면 제자리 회전 우선. 목표가 거의 뒤(±180° 근처)면 alpha 부호가 스캔마다 뒤집히므로
            # 한 번 정한 회전 방향을 유지 (안 그러면 제자리에서 좌우로 떨기만 함)
            pref = self._rot_dir if (self._rot_dir and abs(alpha) > math.radians(100)) else (1.0 if alpha > 0 else -1.0)
            if self._rot_dir and pref != self._rot_dir and self._t - self._t_flip < 1.0:
                pref = self._rot_dir                        # 회전 방향은 1초에 한 번만 바꿈 (좌우 떨림 방지)
            if forced:
                pref = self._force_dir
            for sgn in (pref, -pref):
                if sgn != pref and (forced or abs(alpha) < math.radians(100)):
                    break                                   # 반대로 도는 건 목표가 거의 뒤일 때만 (끼임 직후엔 안 함)
                cmd = self._rotate(pose, pts, sgn, c0)
                if cmd is not None:
                    if sgn != self._rot_dir:
                        self._t_flip = self._t
                    self._rot_dir = sgn
                    return self._out(cmd)
            # 제자리에서 못 돎 (벽 옆·구석): 앞뒤로 조금씩 움직이며 목표 쪽으로 트는 작은 원호 (세 번 꺾어 돌기)
            cmd = self._turn_arc(pose, pts, pref, c0)
            if cmd is not None:
                self.stats["turn_arc"] += 1
                return self._out(cmd)
            # 그것도 안 되면 뒤로 조금 빠짐
            back = self._rollout(pose, np.array([-self.v_back]), np.array([0.0]))
            if self._box_clearance(back, pts)[0, :3].min() >= min(self.margin, c0 - 0.02):
                self.best_traj = back[0]
                self.stats["back_rot"] += 1
                return self._out(Command(-self.v_back, 0.0))
        else:
            self._rot_dir = 0.0

        if ok.any() and (vs[ok] > 0.05).any():
            i = int(np.argmax(np.where(ok, score, -np.inf)))
            if vs[i] < 0.05 and dmin[i] < self.dyn_margin:
                self.stats["dyn_slow"] += 1
            self.best_traj = traj[i]
            dist_goal = float(np.hypot(*(goal - pose[:2])))
            v = min(float(vs[i]), 0.4 + 0.5 * dist_goal)
            return self._out(Command(v, float(ws[i])))

        # 앞으로 못 감: 움직이는 물체가 다가오면 뒤로 물러남
        threat = self._approaching(pose, tracks)
        if threat is not None:
            back = self._rollout(pose, np.array([-self.v_back]), np.array([0.0]))
            if self._box_clearance(back, pts).min() >= min(self.margin, c0 - 0.02):
                self.yielding = True
                self.stats["yield"] += 1
                self.best_traj = back[0]
                return self._out(Command(-self.v_back, 0.0, blocked=True, dynamic=True))
        self.stats["no_path"] += 1
        # 바로 앞(또는 옆)에 붙어 있어 앞으로 갈 궤적이 없음: 뒤가 비어 있으면 조금 물러남 (제자리에서 좌우로 떨지 않게)
        if c0 < 0.35:
            back = self._rollout(pose, np.array([-self.v_back * 0.6]), np.array([0.0]))
            if self._box_clearance(back[:, :4], pts).min() >= min(self.margin, c0 - 0.02):
                self.best_traj = back[0]
                self.stats["back_block"] += 1
                return self._out(Command(-self.v_back * 0.6, 0.0, blocked=True))
        # 돌 수 있으면 목표 쪽으로 천천히 회전, 아니면 정지
        rot = ok & (vs < 0.05) & (np.abs(ws) > 0.1)
        w = 0.0
        if rot.any():
            cand = np.where(rot & (np.sign(ws) == (self._force_dir if forced else np.sign(alpha))), ws, 0.0)
            w = float(cand[np.argmax(np.abs(cand))]) * 0.5
        return self._out(Command(0.0, w, blocked=True, dynamic=threat is not None or self._near_dyn(pose, tracks)))

    def _turn_arc(self, pose: np.ndarray, pts: np.ndarray, sgn: float, c0: float) -> Command | None:
        """제자리 회전이 막혔을 때: v = ±0.25, w = sgn 방향 원호 중 1초 동안 안 닿고 여유가 가장 큰 것.
        벽에서 멀어지는 쪽(여유 증가)을 우선하므로 몇 번 앞뒤로 오가며 방향을 바꿈."""
        best, best_s = None, -np.inf
        for v in (0.25, -0.25):
            for w in (self.w_max, self.w_max * 0.6):
                tr = self._rollout(pose, np.array([v]), np.array([sgn * w]))[:, :5]
                cl = self._box_clearance(tr, pts)
                if cl.min() < min(self.margin * 0.5, c0 - 0.02):
                    continue
                sc = float(cl[0, -1]) + 0.1 * w + (0.05 if v > 0 else 0.0)
                if sc > best_s:
                    best, best_s = (v, sgn * w, tr[0]), sc
        if best is None:
            return None
        self.best_traj = best[2]
        return Command(best[0], best[1])

    def _rotate(self, pose: np.ndarray, pts: np.ndarray, sgn: float, c0: float) -> Command | None:
        """sgn 방향 제자리 회전: 차체가 0.6초 동안 돌아도 안 닿는 가장 빠른 각속도."""
        for w in (self.w_max, self.w_max * 0.6, self.w_max * 0.3):
            tr = self._rollout(pose, np.array([0.0]), np.array([sgn * w]))
            if self._box_clearance(tr[:, :3], pts).min() >= min(self.margin * 0.5, c0 - 0.02):
                self.best_traj = None
                return Command(0.0, sgn * w)
        return None

    def escape_cmd(self, pose: np.ndarray, scan: Scan | None, extra: np.ndarray | None = None) -> "Command":
        """끼임 탈출: 뒤가 비면 후진, 아니면 앞이 비면 천천히 전진, 둘 다 막히면 정지."""
        pts = self._obstacle_points(pose, scan, extra)
        c0 = float(self._box_clearance(pose[None, None], pts)[0, 0])
        thr = min(self.margin * 0.5, c0 - 0.02)
        for v in (-0.3, 0.2):
            tr = self._rollout(pose, np.array([v]), np.array([0.0]))
            if self._box_clearance(tr[:, :3], pts).min() >= thr:
                return self._out(Command(v, 0.0))
        return self._out(Command(0.0, 0.0, blocked=True))

    # ── 탈출 동작 탐색 (오래 같은 자리에 갇혔을 때, Explorer가 부름) ──
    @staticmethod
    def _integrate(p: np.ndarray, v: float, w: float, T: float, dt: float = 0.1) -> np.ndarray:
        out, q = [], p.astype(float).copy()
        for _ in range(max(1, int(round(T / dt)))):
            q = q.copy()
            q[2] += w * dt
            q[:2] += v * dt * np.array([math.cos(q[2]), math.sin(q[2])])
            out.append(q)
        return np.array(out)

    def target_heading(self, pose: np.ndarray, ahead: float = 1.0) -> float | None:
        """경로에서 ahead m 넘게 떨어진 첫 점 방향 (없으면 None)."""
        for q in self.path[self.idx:] if self.path else []:
            if np.hypot(*(q - pose[:2])) > ahead:
                return math.atan2(q[1] - pose[1], q[0] - pose[0])
        return None

    def plan_escape(self, pose: np.ndarray, scan: Scan | None, extra: np.ndarray | None, heading: float) -> list[tuple[float, float, float]] | None:
        """갇힌 자세에서 heading(경로 방향)으로 돌아설 수 있는 짧은 동작 조합을 라이다 점에 대고 미리 굴려 찾는다.
        1단계: 전진·후진·정지 × 좌·우 곡선 (1~2초), 2단계: 제자리 회전으로 heading까지. 차체가 지금보다 더 파고들지 않는 것만.
        돌려줌: [(v, w, 초), …] 가장 짧은 것, 없으면 None.
        (2026-12-06 sim2d seed 0: 기둥 모서리가 차체 옆에 닿아 필요한 쪽 제자리 회전이 막힘 → 3초 반대 회전·1.5초 후진으로는 같은 자세로 복귀, 700초 갇힘)"""
        pts = self._obstacle_points(pose, scan, extra)
        c0 = float(self._box_clearance(pose[None, None], pts)[0, 0])
        thr = min(self.margin * 0.5, c0 - 0.02)
        w_rot = 0.8
        best = None
        for v in (-0.3, 0.0, 0.3, 0.5):
            for w in (-0.8, -0.4, 0.0, 0.4, 0.8):
                if v == 0.0 and w == 0.0:
                    continue
                for T in (1.0, 2.0):
                    tr = self._integrate(pose, v, w, T)
                    if self._box_clearance(tr[None], pts).min() < thr:
                        continue
                    end = tr[-1]
                    need = math.remainder(heading - end[2], 2 * math.pi)
                    if abs(need) < 0.5:
                        seq, total, last = [(v, w, T)], T, tr
                    else:
                        seq = None
                        for a in (need, need - math.copysign(2 * math.pi, need)):       # 짧은 쪽, 긴 쪽
                            Tr = abs(a) / w_rot
                            tr2 = self._integrate(end, 0.0, math.copysign(w_rot, a), Tr)
                            if self._box_clearance(tr2[None], pts).min() >= thr:
                                seq, total, last = [(v, w, T), (0.0, math.copysign(w_rot, a), Tr)], T + Tr, tr2
                                break
                        if seq is None:
                            continue
                    margin_end = float(self._box_clearance(last[-1:][None], pts).min())
                    key = (total, -margin_end)
                    if best is None or key < best[0]:
                        best = (key, seq)
        return None if best is None else best[1]

    def safe(self, pose: np.ndarray, scan: Scan | None, extra: np.ndarray | None, v: float, w: float, T: float = 0.3) -> bool:
        """명령 (v, w)를 T초 하면 차체가 지금보다 더 파고들지 않나 (탈출 동작 실행 중 매 스텝 확인)."""
        pts = self._obstacle_points(pose, scan, extra)
        c0 = float(self._box_clearance(pose[None, None], pts)[0, 0])
        return bool(self._box_clearance(self._integrate(pose, v, w, T)[None], pts).min() >= min(self.margin * 0.5, c0 - 0.02))

    # ── 충돌 예측 (명령이 나가기 직전, Explorer._send) ──
    def _contact(self, pose: np.ndarray, v: float, w: float, tracks: list[Track], T: float) -> tuple[float, float, Track | None]:
        """명령 (v, w)를 T초 유지할 때 움직이는 물체(등속)와 차체 상자가 guard_gap 안으로 가까워지는 첫 시각 (없으면 inf), 최소 간격, 그 물체."""
        traj = np.concatenate([pose[None], self._rollout(pose, np.array([v]), np.array([w]), T)[0]])
        t = self.dt * np.arange(len(traj))
        c, s = np.cos(traj[:, 2]), np.sin(traj[:, 2])
        first, low, who = math.inf, math.inf, None
        for tr in tracks:
            d = tr.pos + tr.vel * t[:, None] - traj[:, :2]
            gap = np.hypot(np.maximum(np.abs(d[:, 0] * c + d[:, 1] * s) - self.half_len, 0.0),
                           np.maximum(np.abs(-d[:, 0] * s + d[:, 1] * c) - self.half_wid, 0.0)) - tr.radius
            hit = (gap < self.guard_gap) & (gap < gap[0] - 1e-3)       # 지금보다 가까워질 때만 (이미 붙어 있어도 멀어지는 중이면 위험 아님)
            low = min(low, float(gap.min()))
            if hit.any() and t[hit.argmax()] < first:
                first, who = float(t[hit.argmax()]), tr
        return first, low, who

    def guard(self, pose: np.ndarray, scan: Scan | None, extra: np.ndarray | None, tracks: list[Track],
              cmd: Command) -> tuple[Command, float, Track] | None:
        """이 명령대로면 guard_ttc초 안에 움직이는 물체와 부딪히나. 그렇면 (가장 안전한 명령, 충돌까지 초, 물체), 아니면 None.
        후진·제자리 회전·정지(생존자 바라보기)에도 적용: step의 점수는 앞으로 가는 후보에만 물체를 봄."""
        T = self.guard_T
        ttc, low, who = self._contact(pose, cmd.lin, cmd.ang, tracks, T)
        if ttc > self.guard_ttc:
            return None
        pts = self._obstacle_points(pose, scan, extra)
        c0 = float(self._box_clearance(pose[None, None], pts)[0, 0])
        best, best_s = cmd, min(ttc, T) + min(low, 1.0)
        lv, lw, lt = self._guard_last
        for v, w in ((0.0, 0.0), (self.v_max, 0.0), (self.v_max, 0.5), (self.v_max, -0.5), (0.7, 1.0), (0.7, -1.0),
                     (-self.v_back, 0.0), (-self.v_back, 0.6), (-self.v_back, -0.6)):
            if (v or w) and self._box_clearance(self._rollout(pose, np.array([v]), np.array([w])), pts).min() < min(self.margin, c0 - 0.02):
                continue                                     # 피하다가 벽·잔해에 닿음
            t2, low2, _ = self._contact(pose, v, w, tracks, T)
            s = min(t2, T) + min(low2, 1.0) + (0.4 if (v, w) == (lv, lw) and self._t - lt < 0.5 else 0.0)   # 고른 쪽을 유지 (좌우 떨림 방지)
            if s > best_s + 0.2:                              # 뚜렷이 나을 때만 바꿈 (떨림 방지)
                best, best_s = replace(cmd, lin=v, ang=w), s
        self.v, self.w = best.lin, best.ang
        self._guard_last = (best.lin, best.ang, self._t)
        return best, ttc, who

    def _path_dist(self, q: np.ndarray) -> np.ndarray:
        pts = self.path[max(self.idx - 1, 0):self.idx + 4]
        if len(pts) < 2:
            return np.zeros(len(q))
        out = np.full(len(q), np.inf)
        for a, b in zip(pts[:-1], pts[1:]):
            ab = b - a
            L2 = float(ab @ ab) or 1e-9
            u = np.clip(((q - a) @ ab) / L2, 0, 1)
            out = np.minimum(out, np.hypot(*(q - (a + u[:, None] * ab)).T))
        return out

    def _approaching(self, pose: np.ndarray, tracks: list[Track], horizon: float = 2.5) -> Track | None:
        for tr in tracks:
            rel = tr.pos - pose[:2]
            dist = float(np.hypot(*rel))
            closing = -float(np.dot(rel, tr.vel)) / max(dist, 1e-3)        # 다가오는 속도
            if closing > 0.2 and (dist - tr.radius - 0.9) / closing < horizon:
                return tr
        return None

    def _near_dyn(self, pose: np.ndarray, tracks: list[Track], r: float = 3.0) -> bool:
        return any(np.hypot(*(t.pos - pose[:2])) < r for t in tracks)

    def _out(self, cmd: Command) -> Command:
        self.v, self.w = cmd.lin, cmd.ang
        return cmd
