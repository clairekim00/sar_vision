"""Unity 없이 자율주행을 닫힌 루프로 시험하는 2D 시뮬레이터.

격자 세계(방·문·기둥)에서 로봇을 cmd_vel로 움직이고, Unity LidarSensor와 같은 형식의 라이다·주행 기록(노이즈 포함)을 만든다.
같은 MappingSession(스캔 정합) + Explorer(경계 탐색)를 그대로 돌려 탐색 면적·위치 오차를 잰다.

    python -m src.autonomy.sim2d --seconds 300           # 결과: logs/autonomy/sim2d.png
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
from .metrics import coverage
from .sensors import GtGrid, Scan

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


class Sim2D:
    def __init__(self, world: GtGrid, start=(8.0, 8.0, 0.0), beams=360, rmax=30.0, seed=1,
                 trans_noise=0.03, rot_noise_per_m=0.01, yaw_bias=0.002, range_noise=0.02):
        self.world = world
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

    def body_free(self, p: np.ndarray) -> bool:
        a = np.linspace(0, 2 * np.pi, 16, endpoint=False)
        ring = p[:2] + 0.6 * np.stack([np.cos(a), np.sin(a)], -1)
        return not self.occupied(np.vstack([ring, p[None, :2]])).any()

    def move(self, lin: float, ang: float, dt: float) -> None:
        lin = float(np.clip(lin, -0.5, 1.2)); ang = float(np.clip(ang, -1.2, 1.2))
        new = self.pose.copy()
        new[2] = (new[2] + ang * dt + np.pi) % (2 * np.pi) - np.pi
        new[:2] += lin * dt * np.array([math.cos(new[2]), math.sin(new[2])])
        if self.body_free(new):
            moved = float(np.hypot(*(new[:2] - self.pose[:2])))
            dth = (new[2] - self.pose[2] + np.pi) % (2 * np.pi) - np.pi
            self.pose = new
        else:
            self.collisions += 1
            moved, dth = 0.0, 0.0
        # 주행 기록: 실제 이동 + 노이즈 (LidarSensor.cs와 같은 모델)
        sq = math.sqrt(moved)
        nf = moved * np.sign(lin) + self.rng.normal(0, self.tn * sq) if moved else 0.0
        nth = dth + (self.rng.normal(0, 0.03 * math.sqrt(abs(dth)) + self.rn * sq) + self.yb * moved if (moved or dth) else 0.0)
        th = self.odom[2] + nth / 2
        self.odom[:2] += nf * np.array([math.cos(th), math.sin(th)])
        self.odom[2] = (self.odom[2] + nth + np.pi) % (2 * np.pi) - np.pi
        self.t += dt

    def scan(self) -> Scan:
        inc = 2 * np.pi / self.beams
        rel = -np.pi + inc * np.arange(self.beams)
        a = self.pose[2] + rel
        steps = np.arange(0.05, self.rmax, self.world.cell * 0.5)
        pts = self.pose[:2][None, None] + steps[None, :, None] * np.stack([np.cos(a), np.sin(a)], -1)[:, None, :]
        hit = self.occupied(pts)
        first = np.where(hit.any(1), hit.argmax(1), -1)
        r = np.where(first >= 0, steps[np.clip(first, 0, None)], 0.0)
        r = np.where(r > 0, np.clip(r + self.rng.normal(0, self.rgn, r.shape), 0.05, self.rmax), 0.0).astype(np.float32)
        self.seq += 1
        return Scan(self.seq, self.t, self.odom.copy(), self.pose.copy(), -np.pi, inc, self.rmax, r)


def run(seconds: float = 300.0, seed: int = 0, out=None) -> MappingSession:
    world = make_world(seed=seed)
    sim = Sim2D(world, seed=seed + 1)
    sess = MappingSession(cell=0.5)
    sess.on_gt_grid(world)
    sent: list[dict] = []
    ex = Explorer(lambda m: sent.append(m) or True)
    cmd = {"lin": 0.0, "ang": 0.0}
    dt, t0 = 0.1, time.perf_counter()
    timeline = []
    while sim.t < seconds and not ex.finished:
        s = sim.scan()
        sess.on_scan(s)
        c = ex.step(sess.maps["slam"], sess.pose["slam"], s, sim.t)
        cmd = {"lin": c.lin, "ang": c.ang}
        sess.overlay = ex.plan
        for _ in range(2):                       # 라이다 10 Hz, 물리 20 Hz
            sim.move(cmd["lin"], cmd["ang"], dt / 2)
        if int(sim.t * 10) % 300 == 0:
            sc = sess.scores()["gt"]
            timeline.append((sim.t, sc.known_m2))
            log.info("t=%3.0fs 주행 %.0f m, 관측 %.0f m², slam 위치 오차 %.2f m", sim.t, sess.distance, sc.known_m2,
                     sess.error_stats("slam")[0])
    wall = time.perf_counter() - t0
    log.info("2D 시뮬 끝: %.0f초 (실제 %.0f초), %s, 충돌 %d번\n%s\n탐색률 (정답 빈 칸 중 관측): 정답 위치 지도 %.1f%%, 스캔 정합 지도 %.1f%%",
             sim.t, wall, "탐색 완료" if ex.finished else "시간 끝", sim.collisions, sess.summary(),
             100 * coverage(sess.maps["gt"], world), 100 * coverage(sess.maps["slam"], world))
    viz.save(out or AUTONOMY_DIR / "sim2d.png", sess.render())
    return sess


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    setup_logging("INFO")
    run(a.seconds, a.seed)
