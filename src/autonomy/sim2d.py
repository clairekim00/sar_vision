"""Unity 없이 자율주행을 닫힌 루프로 시험하는 2D 시뮬레이터.

격자 세계(방·문·기둥)에서 로봇을 cmd_vel로 움직이고, Unity LidarSensor와 같은 형식의 라이다·주행 기록(노이즈 포함)을 만든다.
같은 MappingSession(스캔 정합) + Explorer(경계 탐색)를 그대로 돌려 탐색 면적·위치 오차를 잰다.
움직이는 물체(Agent: 문을 오가는 사람, 길을 오가는 차량)는 라이다에 보이고, 로봇을 피하지 않는다 (가장 나쁜 경우).

    python -m src.autonomy.sim2d --seconds 900                    # 결과: logs/autonomy/sim2d.png
    python -m src.autonomy.sim2d --compare --seeds 0 1 2          # pp(2단계) vs dwa(3단계), 움직이는 물체 있음
"""

from __future__ import annotations

import argparse
import logging
import math
import time

import numpy as np

from ..config import AUTONOMY_DIR, setup_logging
from . import viz
from .explore import Explorer
from .mapping import MappingSession
from .depth import camera_rays
from .metrics import coverage
from .sensors import DepthFrame, GtGrid, GtLow, Scan

log = logging.getLogger("sar_vision.autonomy")


def make_world(size_m: float = 60.0, cell: float = 0.25, seed: int = 0) -> GtGrid:
    """바깥 벽 + 방 4개(문 있음) + 기둥."""
    n = int(size_m / cell)
    occ = np.zeros((n, n), np.uint8)
    t = max(1, int(0.3 / cell))

    def wall(x0, y0, x1, y1):   # 미터 단위 사각형
        a, b = int(x0 / cell), int(y0 / cell)
        c, d = int(x1 / cell), int(y1 / cell)
        occ[b:d, a:c] = 1

    wall(0, 0, size_m, 0.3); wall(0, size_m - 0.3, size_m, size_m); wall(0, 0, 0.3, size_m); wall(size_m - 0.3, 0, size_m, size_m)
    # 가운데 가로 벽 (문 2개)
    wall(0, 30, 12, 30.3); wall(15, 30, 40, 30.3); wall(43, 30, 60, 30.3)
    # 세로 벽 (문 1개씩)
    wall(30, 0, 30.3, 10); wall(30, 13, 30.3, 30)
    wall(25, 30, 25.3, 48); wall(25, 51, 25.3, 60)
    # 기둥·잔해
    rng = np.random.default_rng(seed)
    for _ in range(25):
        x, y = rng.uniform(3, size_m - 3, 2)
        if abs(x - 8) < 3 and abs(y - 8) < 3:
            continue
        s = rng.uniform(0.6, 2.0)
        wall(x, y, x + s, y + s)
    return GtGrid(np.array([0.0, 0.0]), cell, occ, 0.8)


BLOCK_H = 0.55          # 이보다 높은 낮은 잔해는 차체(바닥에서 0.55 m 위부터)가 걸림. 낮은 것은 타고 넘음 (Unity RobotController.BodyHalf와 같음)


def make_low_debris(world: GtGrid, n: int = 14, seed: int = 0, keep_out=((8.0, 8.0), 3.0)) -> np.ndarray:
    """라이다 높이(0.8 m) 아래 잔해: (h, w) float32 높이(m), 0 = 없음. 같은 격자(world와 같은 칸)에 만든다.
    2/3은 차체를 막는 높이(0.6~0.75 m), 1/3은 타고 넘는 높이(0.2~0.4 m, 장애물로 표시되면 안 되는 미끼). 기존 벽·기둥 위에는 두지 않음."""
    rng = np.random.default_rng(seed + 100)           # 세계(기둥) 난수와 분리 — 낮은 잔해를 켜도 기존 배치는 그대로
    low = np.zeros(world.occ.shape, np.float32)
    cell = world.cell
    size_m = world.occ.shape[0] * cell
    placed = 0
    while placed < n:
        x, y = rng.uniform(3, size_m - 3, 2)
        w, d = rng.uniform(0.6, 1.4, 2)
        h = rng.uniform(0.6, 0.75) if placed % 3 != 2 else rng.uniform(0.2, 0.4)
        if np.hypot(x - keep_out[0][0], y - keep_out[0][1]) < keep_out[1]:
            continue
        a, b, c, e = int(x / cell), int(y / cell), int((x + w) / cell) + 1, int((y + d) / cell) + 1
        pad = int(1.0 / cell)                            # 벽·기둥에서 1 m 떨어뜨려 문과 좁은 길을 막지 않음
        if world.occ[max(b - pad, 0):e + pad, max(a - pad, 0):c + pad].any() or low[max(b - pad, 0):e + pad, max(a - pad, 0):c + pad].any():
            continue
        low[b:e, a:c] = h
        placed += 1
    return low


class Agent:
    """두 지점 사이를 오가는 원 (사람 반경 0.35 m, 차량 1.1 m). 끝에서 pause초 쉰다."""

    def __init__(self, a, b, speed: float, radius: float, pause: float = 2.0, phase: float = 0.0):
        self.a, self.b = np.array(a, float), np.array(b, float)
        self.speed, self.radius, self.pause = speed, radius, pause
        L = float(np.hypot(*(self.b - self.a)))
        self.period = 2 * (L / speed + pause)
        self.L = L
        self.t = phase * self.period
        self.pos = self.a.copy()
        self.vel = np.zeros(2)
        self._place()

    def _place(self) -> None:
        tm = self.t % self.period
        go = self.L / self.speed
        u = (self.b - self.a) / max(self.L, 1e-6)
        if tm < go:
            self.pos, self.vel = self.a + u * self.speed * tm, u * self.speed
        elif tm < go + self.pause:
            self.pos, self.vel = self.b.copy(), np.zeros(2)
        elif tm < 2 * go + self.pause:
            self.pos, self.vel = self.b - u * self.speed * (tm - go - self.pause), -u * self.speed
        else:
            self.pos, self.vel = self.a.copy(), np.zeros(2)

    def step(self, dt: float) -> None:
        self.t += dt
        self._place()


def make_agents() -> list[Agent]:
    """make_world의 문·통로를 지나다니는 사람 5명 + 오른쪽 아래 방을 오가는 차량 1대."""
    return [
        Agent((13.5, 22), (13.5, 38), 1.4, 0.35, phase=0.0),     # 가운데 벽 왼쪽 문
        Agent((41.5, 22), (41.5, 38), 1.6, 0.35, phase=0.3),     # 가운데 벽 오른쪽 문
        Agent((22, 11.5), (38, 11.5), 1.2, 0.35, phase=0.6),     # 아래 세로 벽 문
        Agent((18, 49.5), (32, 49.5), 1.5, 0.35, phase=0.2),     # 위 세로 벽 문
        Agent((5, 42), (20, 56), 1.3, 0.35, phase=0.8),
        Agent((46, 4), (46, 26), 4.0, 1.1, pause=4.0, phase=0.5),  # 차량
    ]


class Sim2D:
    HALF_LEN, HALF_WID = 0.72, 0.5          # Unity RobotController.BodyHalf와 같은 차체 상자

    def __init__(self, world: GtGrid, start=(8.0, 8.0, 0.0), beams=360, rmax=30.0, seed=1,
                 trans_noise=0.03, rot_noise_per_m=0.01, yaw_bias=0.002, range_noise=0.02, agents=None, low=None):
        self.world = world
        self.low = low                  # (h, w) 낮은 잔해 높이 또는 None
        self.low_contacts = 0           # 낮은 잔해에 걸린 횟수 (걸리기 시작한 순간만 셈)
        self._on_low = False
        self.agents: list[Agent] = list(agents or [])
        self.contacts = 0               # 움직이는 물체와 닿은 횟수 (닿기 시작한 순간만 셈)
        self.contacts_moving = 0        # 그중 로봇이 그쪽으로 움직이고 있던 것 (로봇 잘못)
        self.min_agent_gap = 99.0       # 차체 상자 ↔ 물체 원 최소 거리
        self._touch: set[int] = set()
        self.collisions_agent = 0       # 막힌 이동 중 물체 때문
        self.pose = np.array(start, float)
        self.odom = self.pose.copy()
        self.beams, self.rmax = beams, rmax
        self.rng = np.random.default_rng(seed)
        self.tn, self.rn, self.yb, self.rgn = trans_noise, rot_noise_per_m, yaw_bias, range_noise
        self.t = 0.0
        self.seq = 0
        self.collisions = 0

    def occupied(self, xy: np.ndarray) -> np.ndarray:
        c = np.floor((xy - self.world.origin) / self.world.cell).astype(int)
        h, w = self.world.occ.shape
        out = (c[..., 0] < 0) | (c[..., 0] >= w) | (c[..., 1] < 0) | (c[..., 1] >= h)
        ok = ~out
        out[ok] = self.world.occ[c[..., 1][ok], c[..., 0][ok]] > 0
        return out

    def low_height(self, xy: np.ndarray) -> np.ndarray:
        """월드 점 (…, 2)의 낮은 잔해 높이 (m), 없으면 0."""
        out = np.zeros(xy.shape[:-1], np.float32)
        if self.low is None:
            return out
        c = np.floor((xy - self.world.origin) / self.world.cell).astype(int)
        h, w = self.low.shape
        ok = (c[..., 0] >= 0) & (c[..., 0] < w) & (c[..., 1] >= 0) & (c[..., 1] < h)
        out[ok] = self.low[c[..., 1][ok], c[..., 0][ok]]
        return out

    def _box_points(self, p: np.ndarray) -> np.ndarray:
        hl, hw = self.HALF_LEN, self.HALF_WID
        xs = np.linspace(-hl, hl, 7); ys = np.linspace(-hw, hw, 5)
        loc = np.concatenate([np.stack([xs, np.full_like(xs, hw)], -1), np.stack([xs, np.full_like(xs, -hw)], -1),
                              np.stack([np.full_like(ys, hl), ys], -1), np.stack([np.full_like(ys, -hl), ys], -1), [[0, 0]]])
        c, s = math.cos(p[2]), math.sin(p[2])
        return p[:2] + loc @ np.array([[c, s], [-s, c]])

    def agent_gap(self, p: np.ndarray, ag: Agent) -> float:
        d = ag.pos - p[:2]
        c, s = math.cos(p[2]), math.sin(p[2])
        lx, ly = d[0] * c + d[1] * s, -d[0] * s + d[1] * c
        return float(np.hypot(max(abs(lx) - self.HALF_LEN, 0), max(abs(ly) - self.HALF_WID, 0))) - ag.radius

    def body_free(self, p: np.ndarray) -> str | None:
        """움직일 수 없으면 이유 ("static"/"agent"). 물체와 이미 겹쳐 있으면(물체가 로봇 쪽으로 걸어 들어옴) 멀어지는 이동은 허용."""
        if self.occupied(self._box_points(p)).any():
            return "static"
        if self.low is not None and (self.low_height(self._box_points(p)) >= BLOCK_H).any():
            return "low"                                  # 라이다에 안 보이는 낮은 잔해에 차체가 걸림
        for ag in self.agents:
            g = self.agent_gap(p, ag)
            if g <= 0 and g < self.agent_gap(self.pose, ag) - 1e-6:
                return "agent"
        return None

    def move(self, lin: float, ang: float, dt: float) -> None:
        lin = float(np.clip(lin, -0.5, 1.2)); ang = float(np.clip(ang, -1.2, 1.2))
        for ag in self.agents:
            ag.step(dt)
        # 물체와 닿음 (물체는 로봇을 피하지 않고 통과할 수 있음 — 닿은 순간을 셈)
        fwd = np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])
        for i, ag in enumerate(self.agents):
            g = self.agent_gap(self.pose, ag)
            self.min_agent_gap = min(self.min_agent_gap, g)
            if g <= 0.0:
                if i not in self._touch:
                    self._touch.add(i)
                    self.contacts += 1
                    if lin * float(np.dot(fwd, ag.pos - self.pose[:2])) > 0.05:
                        self.contacts_moving += 1
            else:
                self._touch.discard(i)
        new = self.pose.copy()
        new[2] = (new[2] + ang * dt + np.pi) % (2 * np.pi) - np.pi
        new[:2] += lin * dt * np.array([math.cos(new[2]), math.sin(new[2])])
        why = self.body_free(new)
        if why is None:
            moved = float(np.hypot(*(new[:2] - self.pose[:2])))
            dth = (new[2] - self.pose[2] + np.pi) % (2 * np.pi) - np.pi
            self.pose = new
        else:
            self.collisions += 1
            if why == "low" and not self._on_low:
                self.low_contacts += 1
            if why == "agent":
                self.collisions_agent += 1
            moved, dth = 0.0, 0.0
        self._on_low = why == "low"
        # 주행 기록: 실제 이동 + 노이즈 (LidarSensor.cs와 같은 모델)
        sq = math.sqrt(moved)
        nf = moved * np.sign(lin) + self.rng.normal(0, self.tn * sq) if moved else 0.0
        nth = dth + (self.rng.normal(0, 0.03 * math.sqrt(abs(dth)) + self.rn * sq) + self.yb * moved if (moved or dth) else 0.0)
        th = self.odom[2] + nth / 2
        self.odom[:2] += nf * np.array([math.cos(th), math.sin(th)])
        self.odom[2] = (self.odom[2] + nth + np.pi) % (2 * np.pi) - np.pi
        self.t += dt

    # 깊이 카메라 (Unity DepthSensor.cs 기본값과 같음): 앞쪽 0.7 m, 바닥 위 0.45 m, 20° 숙임, 87°x58°, 최대 4 m, 48x24 화소
    DEPTH = dict(w=48, h=24, hfov=87.0, vfov=58.0, pitch=20.0, fwd=0.7, left=0.0, height=0.45, rmax=4.0)

    def depth(self) -> DepthFrame:
        """광선을 따라 걸어가며 바닥(z=0)·벽(전 높이)·낮은 잔해(높이 이하)에 처음 닿는 거리 (z-depth) — 깊이 이미지."""
        c = self.DEPTH
        rays = camera_rays(c["w"], c["h"], c["hfov"], c["vfov"], c["pitch"])        # (h, w, 3), 광축 성분 1
        ct, st = math.cos(self.pose[2]), math.sin(self.pose[2])
        cam = self.pose[:2] + np.array([ct * c["fwd"] - st * c["left"], st * c["fwd"] + ct * c["left"]])
        dxy = np.stack([ct * rays[..., 0] - st * rays[..., 1], st * rays[..., 0] + ct * rays[..., 1]], -1)   # (h, w, 2)
        step = 0.03
        ds = np.arange(0.1, c["rmax"], step)
        pxy = cam + ds[None, None, :, None] * dxy[:, :, None, :]                    # (h, w, k, 2)
        pz = c["height"] + ds[None, None, :] * rays[..., 2:3]                       # (h, w, k)
        hit = (pz <= 0.0) | (self.occupied(pxy) & (pz <= 2.0))
        if self.low is not None:
            hit |= self.low_height(pxy) >= pz
        first = hit.argmax(-1)
        d = np.where(hit.any(-1), ds[first] - step / 2, 0.0)
        noisy = d + self.rng.normal(0.0, 0.002 + 0.0015 * d ** 2)                   # 거리가 멀수록 노이즈 (구조광·ToF 깊이 카메라 수준)
        d = np.where((d > 0) & (self.rng.random(d.shape) > 0.01), np.clip(noisy, 0.1, c["rmax"]), 0.0).astype(np.float32)
        return DepthFrame(self.seq, self.t, c["hfov"], c["vfov"], c["pitch"], c["fwd"], c["left"], c["height"], c["rmax"], d)

    def gt_low(self) -> GtLow | None:
        if self.low is None:
            return None
        return GtLow(self.world.origin.copy(), self.world.cell, (self.low >= BLOCK_H).astype(np.uint8))

    def scan(self) -> Scan:
        inc = 2 * np.pi / self.beams
        rel = -np.pi + inc * np.arange(self.beams)
        a = self.pose[2] + rel
        step = 0.05                                   # 0.125 m 간격이면 거리를 최대 한 칸 길게 재서 차체가 걸림 (Unity는 정확한 레이캐스트)
        steps = np.arange(0.05, self.rmax, step)
        pts = self.pose[:2][None, None] + steps[None, :, None] * np.stack([np.cos(a), np.sin(a)], -1)[:, None, :]
        hit = self.occupied(pts)
        first = np.where(hit.any(1), hit.argmax(1), -1)
        r = np.where(first >= 0, steps[np.clip(first, 0, None)] - step / 2, 0.0)
        if self.agents:                              # 움직이는 물체(원)와 빔의 교차
            d = np.stack([np.cos(a), np.sin(a)], -1)
            for ag in self.agents:
                m = ag.pos - self.pose[:2]
                tc = d @ m
                h2 = ag.radius ** 2 - (float(m @ m) - tc ** 2)
                hit = (h2 > 0) & (tc > 0)
                ta = tc - np.sqrt(np.maximum(h2, 0))
                hit &= (ta > 0.05) & (ta < self.rmax)
                r = np.where(hit & ((r == 0) | (ta < r)), ta, r)
        r = np.where(r > 0, np.clip(r + self.rng.normal(0, self.rgn, r.shape), 0.05, self.rmax), 0.0).astype(np.float32)
        self.seq += 1
        return Scan(self.seq, self.t, self.odom.copy(), self.pose.copy(), -np.pi, inc, self.rmax, r)


def run(seconds: float = 300.0, seed: int = 0, out=None, local: str = "dwa", agents: bool = True,
        quiet: bool = False, loop: bool = True, low: int = 0, depth: bool = False, sim_seed: int | None = None) -> dict:
    """low: 라이다에 안 보이는 낮은 잔해 개수 (0 = 없음), depth: 깊이 카메라로 낮은 장애물을 감지해 계획·회피에 쓰기.
    sim_seed: 센서·주행 기록 노이즈 난수 (기본 seed + 1). 세계(배치)는 그대로 두고 노이즈만 바꿔 결과가 우연인지 볼 때 씀."""
    world = make_world(seed=seed)
    sim = Sim2D(world, seed=(seed + 1) if sim_seed is None else sim_seed, agents=make_agents() if agents else None,
                low=make_low_debris(world, low, seed) if low else None)
    sess = MappingSession(cell=0.5, loop=loop)
    sess.on_gt_grid(world)
    if depth and sim.low is not None:
        sess.on_gt_low(sim.gt_low())
    sent: list[dict] = []
    ex = Explorer(lambda m: sent.append(m) or True, local=local)
    cmd = {"lin": 0.0, "ang": 0.0}
    dt, t0 = 0.1, time.perf_counter()
    timeline = []
    while sim.t < seconds and not ex.finished:
        s = sim.scan()
        sess.on_scan(s)
        if depth:
            sess.on_depth(sim.depth())
        c = ex.step(sess.maps["slam"], sess.pose["slam"], s, sim.t, low_pts=sess.low_points() if depth else None)
        cmd = {"lin": c.lin, "ang": c.ang}
        sess.overlay = ex
        for _ in range(2):                       # 라이다 10 Hz, 물리 20 Hz
            sim.move(cmd["lin"], cmd["ang"], dt / 2)
        if int(sim.t * 10) % 300 == 0 and not quiet:
            sc = sess.scores()["gt"]
            timeline.append((sim.t, sc.known_m2))
            log.info("t=%3.0fs 주행 %.0f m, 관측 %.0f m², slam 위치 오차 %.2f m", sim.t, sess.distance, sc.known_m2,
                     sess.error_stats("slam")[0])
    wall = time.perf_counter() - t0
    res = {"local": local, "seed": seed, "t": sim.t, "finished": ex.finished, "dist": sess.distance,
           "cov": coverage(sess.maps["gt"], world), "slam_err": sess.error_stats("slam")[1],
           "collisions": sim.collisions, "coll_agent": sim.collisions_agent, "contacts": sim.contacts, "contacts_moving": sim.contacts_moving,
           "min_gap": sim.min_agent_gap, "low_contacts": sim.low_contacts,
           **({f"low_{k}": v for k, v in sess.low.score(sim.gt_low(), world).items()} if depth and sess.low is not None and sim.low is not None else {}),
           **ex.stats, **getattr(ex.follower, "stats", {})}
    log.info("2D 시뮬 끝 [%s seed %d]: %.0f초 (실제 %.0f초), %s, 막힌 이동 %d번, 물체 접촉 %d번 (로봇이 다가감 %d), 물체 최소 간격 %.2f m\n%s\n"
             "탐색률 (정답 빈 칸 중 관측): 정답 위치 지도 %.1f%%, 스캔 정합 지도 %.1f%%",
             local, seed, sim.t, wall, ("탐색 완료" if ex.end == "done" else "중단 (막힘)") if ex.finished else "시간 끝",
             sim.collisions, sim.contacts,
             sim.contacts_moving, sim.min_agent_gap, sess.summary(),
             100 * coverage(sess.maps["gt"], world), 100 * coverage(sess.maps["slam"], world))
    if low:
        log.info("낮은 잔해 %d개 (차체를 막는 것 %d개): 걸린 횟수 %d, 깊이 카메라 %s", low, int(round(low * 2 / 3)) , sim.low_contacts,
                 "사용" if depth else "안 씀")
    log.info("탐색 통계: %s", res)
    viz.save(out or AUTONOMY_DIR / "sim2d.png", sess.render())
    return res


def compare(seeds: list[int], seconds: float, agents: bool = True) -> list[dict]:
    rows = []
    for seed in seeds:
        for local in ("pp", "dwa"):
            rows.append(run(seconds, seed, AUTONOMY_DIR / f"sim2d_{local}_s{seed}.png", local, agents, quiet=True))
    cols = [("local", "{}"), ("seed", "{}"), ("t", "{:.0f}"), ("finished", "{}"), ("cov", "{:.1%}"), ("dist", "{:.0f}"),
            ("collisions", "{}"), ("coll_agent", "{}"), ("contacts", "{}"), ("contacts_moving", "{}"), ("min_gap", "{:.2f}"),
            ("blacklisted", "{}"), ("bumps", "{}"), ("blocked_replans", "{}"), ("dyn_waits", "{}"), ("stalls", "{}"),
            ("yield", "{}"), ("back_rot", "{}"), ("back_block", "{}"), ("turn_arc", "{}"), ("slam_err", "{:.2f}")]
    lines = [" | ".join(c for c, _ in cols)]
    for r in rows:
        lines.append(" | ".join(f.format(r.get(c, "-")) for c, f in cols))
    log.info("비교 (움직이는 물체 %s)\n%s", "있음" if agents else "없음", "\n".join(lines))
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--local", default="dwa", choices=["dwa", "pp"])
    ap.add_argument("--no-agents", action="store_true", help="움직이는 물체 없이")
    ap.add_argument("--compare", action="store_true", help="pp vs dwa 비교")
    ap.add_argument("--low", type=int, default=0, help="라이다에 안 보이는 낮은 잔해 개수")
    ap.add_argument("--depth", action="store_true", help="깊이 카메라로 낮은 장애물 감지")
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    a = ap.parse_args()
    setup_logging("INFO")
    if a.compare:
        compare(a.seeds, a.seconds, not a.no_agents)
    else:
        run(a.seconds, a.seed, local=a.local, agents=not a.no_agents, low=a.low, depth=a.depth)
