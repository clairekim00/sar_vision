"""Unity 없이 자율주행을 닫힌 루프로 시험하는 2D 시뮬레이터.

격자 세계(방·문·기둥)에서 로봇을 cmd_vel로 움직이고, Unity LidarSensor와 같은 형식의 라이다·주행 기록(노이즈 포함)을 만든다.
같은 MappingSession(스캔 정합) + Explorer(경계 탐색)를 그대로 돌려 탐색 면적·위치 오차를 잰다.
움직이는 물체(Agent: 문을 오가는 사람, 길을 오가는 차량)는 라이다에 보이고, 로봇을 피하지 않는다 (가장 나쁜 경우).

    python -m src.autonomy.sim2d --seconds 900                    # 결과: logs/autonomy/sim2d.png
    python -m src.autonomy.sim2d --compare --seeds 0 1 2          # pp(2단계) vs dwa(3단계), 움직이는 물체 있음
    python -m src.autonomy.sim2d --people [--check]               # 조난자·카메라 탐지 모델, 생존자 확인 동작 켜기
    python -m src.autonomy.sim2d --slip [N]                       # 궤도형 슬립 모델 + 미끄러운 구역 + IMU (오도메트리·자이로 오차 측정)
"""

from __future__ import annotations

import argparse
import logging
import math
import time

import numpy as np

from ..config import AUTONOMY_DIR, setup_logging
from . import viz
from .dwa import DWAFollower
from .explore import Explorer
from .mapping import MappingSession
from .depth import camera_rays
from .metrics import coverage, pose_error
from .sensors import DepthFrame, GtGrid, GtLow, GtPeople, Scan
from .slam import compose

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


CORRIDOR_GOAL = (4.0, 31.0, 14.0, 41.0)     # 좁은 통로 세계의 끝 방 (x0, y0, x1, y1) — t_goal 채점용


def make_corridor_world(width: float = 2.0, size_m: float = 60.0, cell: float = 0.25) -> GtGrid:
    """좁은 통로 시나리오: 출발 방 → 가로 통로 → 위로 90° → 왼쪽으로 90° → 끝 방 (통로 약 80 m, 폭 width m).
    차체 1.44 × 1.0 m라 제자리 회전에 약 1.75 m가 필요하다 → 폭을 이 근처로 두면 모퉁이에서 회전 처리가 성패를 가름."""
    n = int(size_m / cell)
    occ = np.ones((n, n), np.uint8)
    h = width / 2

    def free(x0, y0, x1, y1):
        occ[int(round(y0 / cell)):int(round(y1 / cell)), int(round(x0 / cell)):int(round(x1 / cell))] = 0

    free(3, 3, 13, 13)                       # 출발 방 (로봇 출발 8, 8)
    free(13, 8 - h, 40 + h, 8 + h)           # 가로 통로 (y = 8)
    free(40 - h, 8 - h, 40 + h, 36 + h)      # 세로 통로 (x = 40)
    free(14, 36 - h, 40 + h, 36 + h)         # 가로 통로 (y = 36), 끝 방으로
    free(*CORRIDOR_GOAL)                     # 끝 방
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



def make_slip_zones(world: GtGrid, n: int = 6, seed: int = 0, keep_out=((8.0, 8.0), 3.0)) -> np.ndarray:
    """미끄러운 바닥 구역 (물·진흙·먼지 덮인 콘크리트): (h, w) bool, world와 같은 칸. 3~6 m 사각형 n개 (바닥에만 의미 있음)."""
    rng = np.random.default_rng(seed + 500)           # 세계 난수와 분리
    zone = np.zeros(world.occ.shape, bool)
    cell = world.cell
    size_m = world.occ.shape[0] * cell
    placed = 0
    while placed < n:
        x, y = rng.uniform(3, size_m - 8, 2)
        w, d = rng.uniform(3.0, 6.0, 2)
        cx, cy = keep_out[0]
        if np.hypot(np.clip(cx, x, x + w) - cx, np.clip(cy, y, y + d) - cy) < keep_out[1]:
            continue
        zone[int(y / cell):int((y + d) / cell) + 1, int(x / cell):int((x + w) / cell) + 1] = True
        placed += 1
    return zone


class TrackSlip:
    """궤도형(스키드 스티어) 슬립 모델. 엔코더(궤도 회전)가 말하는 움직임과 실제 차체 움직임의 차이.

    오도메트리는 보통 바닥에 맞춰 보정됐다고 본다 (보통 바닥에서 평균 슬립 0 = 보정값에 흡수).
        실제 전진 v = v_cmd·(1 − s),  실제 회전 ω = ω_cmd·η
        s, η는 OU 과정(시간 상수 tau초)으로 천천히 변함 — 같은 동작 동안 비슷한 방향으로 미끄러져 오차가 쌓임
        제자리 회전일수록(p = 회전 성분 / 전체 궤도 속도) η의 흔들림이 커짐 (궤도 옆 미끄러짐이 커서 회전량이 들쭉날쭉)
        미끄러운 구역: s 평균 0.25, η 평균 0.7 — 엔코더는 실제보다 더 가고 더 돈 것으로 기록
        막힘(벽·잔해): 차체는 안 움직이지만 궤도는 헛돌아 엔코더는 명령만큼 움직인 것으로 기록
    수치는 오차를 재현하기 위한 모델링 가정이다 (실측값 아님)."""

    TRACK = 0.8                                       # 궤도 중심 간격 (m), 차체 폭 1.0 m
    SURF = {False: dict(s=0.0, s_sd=0.03, eta=1.0, eta_sd=0.04, eta_pivot_sd=0.10),
            True: dict(s=0.25, s_sd=0.10, eta=0.7, eta_sd=0.10, eta_pivot_sd=0.15)}

    def __init__(self, rng: np.random.Generator, tau: float = 2.0, scale: float = 1.0):
        """scale: 슬립 크기 배율 (민감도 실험) — s 평균·표준편차, η의 1에서 벗어난 정도·표준편차에 곱함."""
        self.rng, self.tau = rng, tau
        self.surf = {k: dict(s=c["s"] * scale, s_sd=c["s_sd"] * scale, eta=1 - (1 - c["eta"]) * scale, eta_sd=c["eta_sd"] * scale,
                             eta_pivot_sd=c["eta_pivot_sd"] * scale) for k, c in self.SURF.items()}
        self.zs = 0.0                                 # 표준정규 OU 상태 (전진 슬립, 회전 효율)
        self.ze = 0.0

    def step(self, lin: float, ang: float, dt: float, slippery: bool) -> tuple[float, float]:
        """명령 (lin, ang) → 실제 (lin, ang)."""
        a = math.exp(-dt / self.tau)
        k = math.sqrt(1 - a * a)
        self.zs = a * self.zs + k * float(self.rng.normal())
        self.ze = a * self.ze + k * float(self.rng.normal())
        c = self.surf[slippery]
        rot = abs(ang) * self.TRACK / 2
        p = rot / (abs(lin) + rot) if (abs(lin) + rot) > 1e-6 else 0.0
        s = float(np.clip(c["s"] + c["s_sd"] * self.zs, -0.05, 0.6))
        eta = float(np.clip(c["eta"] + (c["eta_sd"] + c["eta_pivot_sd"] * p) * self.ze, 0.3, 1.2))
        return lin * (1 - s), ang * eta


class Imu:
    """MEMS IMU (2D): 자이로 z(rad/s) + 앞 방향 가속도(m/s²). 자이로 바이어스는 랜덤 워크.
    수치(가정, 보급형 MEMS): 자이로 노이즈 0.004 rad/s(샘플당, 20 Hz), 처음 바이어스 ±0.0003 rad/s(정지 보정 뒤 남는 값, 약 60°/h),
    바이어스 랜덤 워크 2e-5 rad/s/√s, 가속도 노이즈 0.05 m/s²."""

    def __init__(self, rng: np.random.Generator, gyro_sd=0.004, bias0=0.0003, bias_rw=2e-5, acc_sd=0.05, scale: float = 1.0):
        """scale: 노이즈·바이어스 배율 (민감도 실험)."""
        gyro_sd, bias0, bias_rw, acc_sd = gyro_sd * scale, bias0 * scale, bias_rw * scale, acc_sd * scale
        self.rng = rng
        self.gyro_sd, self.bias_rw, self.acc_sd = gyro_sd, bias_rw, acc_sd
        self.bias = float(rng.uniform(-bias0, bias0))
        self.v_prev = 0.0
        self.buf: list[tuple[float, float, float]] = []   # (t, gyro_z, acc_x), sim.imu()가 꺼내감

    def sample(self, t: float, w_true: float, v_true: float, dt: float) -> None:
        self.bias += self.bias_rw * math.sqrt(dt) * float(self.rng.normal())
        g = w_true + self.bias + self.gyro_sd * float(self.rng.normal())
        acc = (v_true - self.v_prev) / dt + self.acc_sd * float(self.rng.normal())
        self.v_prev = v_true
        self.buf.append((t, g, acc))

class Agent:
    """두 지점 사이를 오가는 원 (사람 반경 0.35 m, 차량 1.1 m). 끝에서 pause초 쉰다."""

    def __init__(self, a, b, speed: float, radius: float, pause: float = 2.0, phase: float = 0.0, height: float = 2.0):
        self.a, self.b = np.array(a, float), np.array(b, float)
        self.speed, self.radius, self.pause = speed, radius, pause
        self.height = height            # 0.8 m(라이다 높이)보다 낮으면 라이다에 안 보임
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


def make_people(world: GtGrid, n: int = 8, n_false: int = 8, seed: int = 0, start=(8.0, 8.0)) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """조난자 n명과 '사람처럼 보이는 잔해'(거짓 탐지 원인) n_false개를 빈 칸에 둔다 (벽·기둥에서 0.6 m 이상, 시작점에서 6 m 이상).
    돌려줌: (위치 (n+n_false, 2), 탐지 배율 (사람마다 다르게 0.4~1.0, 거짓은 0.2), 진짜 여부)."""
    rng = np.random.default_rng(seed + 200)           # 세계·낮은 잔해 난수와 분리 — 사람을 켜도 기존 배치·주행은 그대로
    occ = world.occ.astype(bool)
    pad = int(0.6 / world.cell)
    size_m = occ.shape[0] * world.cell
    pts, gain = [], []
    while len(pts) < n + n_false:
        x, y = rng.uniform(2, size_m - 2, 2)
        a, b = int(x / world.cell), int(y / world.cell)
        if occ[max(b - pad, 0):b + pad + 1, max(a - pad, 0):a + pad + 1].any() or np.hypot(x - start[0], y - start[1]) < 6.0:
            continue
        if any(np.hypot(x - q[0], y - q[1]) < 5.0 for q in pts):
            continue
        pts.append((x, y))
        gain.append(rng.uniform(0.4, 1.0) if len(pts) <= n else 0.2)
    real = np.arange(n + n_false) < n
    return np.array(pts), np.array(gain), real


# 사람 탐지 모델 (2026-12-06 Unity 녹화 1개에서 잼: 보이는 프레임 중 관측이 생긴 비율, 거리별)
# 3 m 안은 Locator가 버림(박스가 잘림), 20 m 넘으면 거의 안 잡힘. 위치 오차는 거리와 무관하게 중앙값 약 1.2 m
DET_P = ((3.0, 0.0), (12.0, 0.55), (20.0, 0.35), (25.0, 0.04))      # (이 거리 미만이면, 확률)
CAM_HFOV = math.radians(102.0)
OBS_SIGMA = 1.0                                                      # 축마다 (m): 2차원 오차 중앙값 ≈ 1.18 m


class Sim2D:
    HALF_LEN, HALF_WID = 0.72, 0.5          # Unity RobotController.BodyHalf와 같은 차체 상자

    def __init__(self, world: GtGrid, start=(8.0, 8.0, 0.0), beams=360, rmax=30.0, seed=1,
                 trans_noise=0.03, rot_noise_per_m=0.01, yaw_bias=0.002, range_noise=0.02, agents=None, low=None, people=None, slip=None,
                 slip_scale: float = 1.0, imu_scale: float = 1.0):
        self.world = world
        self.slip_zone = slip            # make_slip_zones 결과(bool 격자) 또는 None = 슬립 모델 끔 (기존 동작: 주행 기록 = 실제 이동 + 노이즈)
        self.track = TrackSlip(np.random.default_rng(seed + 600), scale=slip_scale) if slip is not None else None
        self.imu_dev = Imu(np.random.default_rng(seed + 700), scale=imu_scale) if slip is not None else None
        self.slip_time = 0.0             # 미끄러운 구역에서 움직인 시간 (초)
        self.people = people            # make_people 결과 또는 None
        self.prng = np.random.default_rng(seed + 300)   # 사람 탐지 난수 (주행 노이즈 난수와 분리 — 사람을 켜도 주행은 그대로)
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
        cmd_lin, cmd_ang = lin, ang
        if self.track is not None:
            slippery = self.on_slip(self.pose)
            if slippery and (lin or ang):
                self.slip_time += dt
            lin, ang = self.track.step(lin, ang, dt, slippery)      # 실제 움직임 (명령보다 덜 가고 덜 돎)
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
        if self.imu_dev is not None:
            self.imu_dev.sample(self.t + dt, dth / dt, math.copysign(moved, lin) / dt, dt)
        if self.track is not None:
            # 엔코더: 궤도가 돈 만큼 (명령), 막혀도 헛돎. 보통 바닥에 맞춘 보정이라 슬립을 모름
            moved, dth = abs(cmd_lin) * dt, cmd_ang * dt
            lin = cmd_lin
        # 주행 기록: 실제 이동 + 노이즈 (LidarSensor.cs와 같은 모델). 슬립 모델을 켜면 '실제 이동' 대신 엔코더 값
        sq = math.sqrt(moved)
        nf = moved * np.sign(lin) + self.rng.normal(0, self.tn * sq) if moved else 0.0
        nth = dth + (self.rng.normal(0, 0.03 * math.sqrt(abs(dth)) + self.rn * sq) + self.yb * moved if (moved or dth) else 0.0)
        th = self.odom[2] + nth / 2
        self.odom[:2] += nf * np.array([math.cos(th), math.sin(th)])
        self.odom[2] = (self.odom[2] + nth + np.pi) % (2 * np.pi) - np.pi
        self.t += dt

    def on_slip(self, p: np.ndarray) -> bool:
        if self.slip_zone is None:
            return False
        i, j = int(p[1] / self.world.cell), int(p[0] / self.world.cell)
        h, w = self.slip_zone.shape
        return 0 <= i < h and 0 <= j < w and bool(self.slip_zone[i, j])

    def imu(self) -> list[tuple[float, float, float]]:
        """지난 호출 뒤 쌓인 IMU 샘플 (t, gyro_z, acc_x). 슬립 모델을 끄면 빈 목록."""
        if self.imu_dev is None:
            return []
        out, self.imu_dev.buf = self.imu_dev.buf, []
        return out

    # 깊이 카메라 (Unity DepthSensor.cs 기본값과 같음): 앞쪽 0.7 m, 바닥 위 0.45 m, 20° 숙임, 87°x58°, 최대 4 m, 48x24 화소
    DEPTH = dict(w=48, h=24, hfov=87.0, vfov=58.0, pitch=20.0, fwd=0.7, left=0.0, height=0.45, rmax=4.0)

    REAR = dict(DEPTH, fwd=-0.7, pitch=12.0, rmax=8.0, yaw=180.0)       # 후방 고정 카메라 (Unity RearCamera.cs와 같은 값)

    def depth(self, rear: bool = False) -> DepthFrame:
        """광선을 따라 걸어가며 바닥(z=0)·벽(전 높이)·낮은 잔해(높이 이하)에 처음 닿는 거리 (z-depth) — 깊이 이미지."""
        c = self.REAR if rear else self.DEPTH
        yaw = math.radians(c.get("yaw", 0.0))
        rays = camera_rays(c["w"], c["h"], c["hfov"], c["vfov"], c["pitch"])        # (h, w, 3), 광축 성분 1
        ct, st = math.cos(self.pose[2]), math.sin(self.pose[2])
        cam = self.pose[:2] + np.array([ct * c["fwd"] - st * c["left"], st * c["fwd"] + ct * c["left"]])
        ct, st = math.cos(self.pose[2] + yaw), math.sin(self.pose[2] + yaw)
        dxy = np.stack([ct * rays[..., 0] - st * rays[..., 1], st * rays[..., 0] + ct * rays[..., 1]], -1)   # (h, w, 2)
        step = 0.03
        ds = np.arange(0.1, c["rmax"], step)
        pxy = cam + ds[None, None, :, None] * dxy[:, :, None, :]                    # (h, w, k, 2)
        pz = c["height"] + ds[None, None, :] * rays[..., 2:3]                       # (h, w, k)
        hit = (pz <= 0.0) | (self.occupied(pxy) & (pz <= 2.0))
        if self.low is not None:
            hit |= self.low_height(pxy) >= pz
        if rear:                                                                    # 움직이는 물체 (앞 카메라는 기존 비교를 위해 안 넣음)
            for ag in self.agents:
                hit |= (((pxy - ag.pos) ** 2).sum(-1) <= ag.radius ** 2) & (pz <= ag.height)
        first = hit.argmax(-1)
        d = np.where(hit.any(-1), ds[first] - step / 2, 0.0)
        noisy = d + self.rng.normal(0.0, 0.002 + 0.0015 * d ** 2)                   # 거리가 멀수록 노이즈 (구조광·ToF 깊이 카메라 수준)
        d = np.where((d > 0) & (self.rng.random(d.shape) > 0.01), np.clip(noisy, 0.1, c["rmax"]), 0.0).astype(np.float32)
        return DepthFrame(self.seq, self.t, c["hfov"], c["vfov"], c["pitch"], c["fwd"], c["left"], c["height"], c["rmax"], d, c.get("yaw", 0.0))

    def detect_people(self) -> list[tuple[float, float, float, float]]:
        """카메라 한 프레임의 사람 탐지: 로봇 기준 (앞 m, 왼쪽 m, 신뢰도, 거리). 정면 CAM_HFOV 안, 벽·기둥에 안 가리고, 거리별 확률.
        실제처럼 위치에 오차가 있고, 사람처럼 보이는 잔해도 가끔 잡힘."""
        if self.people is None:
            return []
        pts, gain, real = self.people
        out = []
        c, s_ = math.cos(self.pose[2]), math.sin(self.pose[2])
        for p, g, rl in zip(pts, gain, real):
            d = p - self.pose[:2]
            r = float(np.hypot(*d))
            if r >= DET_P[-1][0] or abs(math.remainder(math.atan2(d[1], d[0]) - self.pose[2], 2 * math.pi)) > CAM_HFOV / 2:
                continue
            prob = next((q for lim, q in DET_P if r < lim), 0.0) * g
            if prob <= 0 or self.prng.random() >= prob:
                continue
            n = max(2, int(r / (self.world.cell * 0.5)))
            seg = self.pose[:2] + d[None] * np.linspace(0, 1, n)[:, None] * max(r - 0.6, 0) / max(r, 1e-6)
            if self.occupied(seg).any():
                continue
            o = d + self.prng.normal(0, OBS_SIGMA, 2)
            fx, ly = c * o[0] + s_ * o[1], -s_ * o[0] + c * o[1]
            conf = self.prng.uniform(0.4, 0.95) if rl else self.prng.uniform(0.35, 0.7)
            out.append((float(fx), float(ly), float(conf), float(np.hypot(fx, ly))))
        return out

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
                if ag.height < 0.8:
                    continue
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
        quiet: bool = False, loop: bool = True, low: int = 0, depth: bool = False, sim_seed: int | None = None,
        people: bool = False, check: bool = False, verify: bool = False, slip: int | None = None, ekf: bool = False, dwa_kw: dict | None = None,
        slip_scale: float = 1.0, imu_scale: float = 1.0, rth: bool = False, mission_time: float | None = None,
        expected: int | None = None, park: tuple[float, float] | None = None, corridor: float | None = None, deep_retry: bool = False,
        guard: bool = False, rear: bool = False, low_agents: bool = False, late: bool = False) -> dict:
    """low: 라이다에 안 보이는 낮은 잔해 개수 (0 = 없음), depth: 깊이 카메라로 낮은 장애물을 감지해 계획·회피에 쓰기.
    sim_seed: 센서·주행 기록 노이즈 난수 (기본 seed + 1). 세계(배치)는 그대로 두고 노이즈만 바꿔 결과가 우연인지 볼 때 씀.
    slip: None = 슬립 모델 끔, 정수 = 궤도 슬립 모델 + IMU + 미끄러운 구역 개수 (0이면 구역 없이 보통 바닥 슬립만).
    ekf: 엔코더 + 자이로 EKF 예측을 스캔 정합 시작 위치로 (slip과 같이, IMU가 있어야 함).
    dwa_kw: DWAFollower 설정 (no_idle, eta_spread, rot_pen 등 — dwa.py).
    rth: 출발점 복귀. mission_time: 임무 시간 한도 (초), expected: 신고된 요구조자 수 (None이고 people이면 실제 인원 = 신고가 정확한 경우).
    rth면 seconds는 시뮬 상한 (복귀가 늦어지는 경우를 보려고 mission_time보다 넉넉히).
    corridor: 통로 폭(m)을 주면 방 세계 대신 좁은 통로 세계 (make_corridor_world). 움직이는 물체·사람·낮은 잔해 없음,
    결과에 t_goal (끝 방에 처음 들어간 시각, 정답 위치로 채점).
    guard: 충돌 예측 (dwa.guard), rear: 후방 고정 깊이 카메라, low_agents: 움직이는 물체 절반을 라이다보다 낮게.
    late: 나중에 들르기 (explore.late_check, rth·mission_time·check와 같이).
    deep_retry: 와서 봤는데도 남은 경계를 경계 쪽 칸으로 한 번 더 (planner.py, 기본 끔)."""
    if corridor is not None:
        if people or low:
            raise ValueError("corridor 세계는 people·low를 지원하지 않음")
        world, agents = make_corridor_world(corridor), False
    else:
        world = make_world(seed=seed)
    t_goal = None
    sim = Sim2D(world, seed=(seed + 1) if sim_seed is None else sim_seed, agents=make_agents() if agents else None,
                low=make_low_debris(world, low, seed) if low else None,
                people=make_people(world, seed=seed) if people else None,
                slip=(make_slip_zones(world, slip, seed) if slip else np.zeros(world.occ.shape, bool)) if slip is not None else None,
                slip_scale=slip_scale, imu_scale=imu_scale)
    if ekf and slip is None:
        raise ValueError("ekf는 IMU가 필요하므로 slip과 같이 써야 함")
    sess = MappingSession(cell=0.5, loop=loop, ekf=ekf)
    sess.on_gt_grid(world)
    if people:
        pts, _, real = sim.people
        sess.locator.gt = GtPeople([f"P{i}" for i in range(int(real.sum()))], pts[real])     # 채점용 정답
    if depth and sim.low is not None:
        sess.on_gt_low(sim.gt_low())
    sent: list[dict] = []
    ex = Explorer(lambda m: sent.append(m) or True, local=local,
                  follower=DWAFollower(**dwa_kw) if (dwa_kw and local == "dwa") else None)
    ex.check_enabled = check
    ex.guard_enabled = guard
    ex.late_check = late
    if low_agents:                                   # 물체 절반을 라이다에 안 보이는 높이로
        for ag in sim.agents[::2]:
            ag.height = 0.6
    ex.planner.deep_retry = deep_retry
    ex.verify, ex.survivors = verify, sess.locator.map
    if rth:
        ex.rth, ex.mission_time = True, mission_time
        ex.expected_survivors = expected if expected is not None else (int(sim.people[2].sum()) if people else None)
    start_xy = sim.pose[:2].copy()
    rth_d0 = t_home = None
    cmd = {"lin": 0.0, "ang": 0.0}
    dt, t0 = 0.1, time.perf_counter()
    timeline = []
    fid = 0
    sus = conf = None
    perr = {"odom": [], "slam": [], "gyro": [], "fused": []}     # 스캔마다 (위치 오차 m, 방향 오차 도) — 시간 기준 (제자리 회전 구간도 포함)
    gyro_yaw = None                                  # 자이로만 적분한 방향 (EKF 전 기준선)
    while sim.t < seconds and not (ex.finished and ex.check is None):
        s = sim.scan()
        imu = sim.imu() if slip is not None else None
        sess.on_scan(s, imu)
        for k in ("odom", "slam", "fused"):
            if k in sess.pose:
                perr[k].append(pose_error(sess.pose[k], s.gt))
        if slip is not None:
            if gyro_yaw is None:
                gyro_yaw = float(s.gt[2])            # 지도 기준과 같게 첫 방향만 맞춤 (MappingSession.origin과 같은 규칙)
            else:
                gyro_yaw += sum(g for _, g, _ in imu) * (dt / 2)
            perr["gyro"].append((0.0, pose_error(np.array([0.0, 0.0, gyro_yaw]), np.array([0.0, 0.0, s.gt[2]]))[1]))
        if depth:
            sess.on_depth(sim.depth())
        if rear:
            sess.on_depth(sim.depth(rear=True))
        if people:
            for _ in range(2):                   # 카메라 약 20 fps (Unity 18 fps), 라이다 10 Hz
                fid += 1
                for fx, ly, cf, rg in sim.detect_people():
                    m = compose(sess.pose["slam"], np.array([fx, ly, 0.0]))         # 실제처럼 스캔 정합 위치로 지도 좌표
                    sess.locator.map.add(float(m[0]), float(m[1]), cf, rg, sim.t, fid)
            sus, conf = sess.locator.map.suspects(**ex.suspect_kw(sim.t))
        if park is not None and ex.park_xy is None and ex.home is not None:
            ex.park_xy = ex.home + np.asarray(park, float)          # 출발점 기준 주차 위치 (임무 정보)
        c = ex.step(sess.maps["slam"], sess.pose["slam"], s, sim.t, low_pts=sess.low_points() if depth or rear else None, rear=sess.take_rear(),
                    suspects=sus if check else None, confirmed=conf if (check or rth) else None)
        if rth and rth_d0 is None and ex.mode != "explore":
            rth_d0 = sess.distance
        if rth and t_home is None and ex.mode in ("park", "home"):     # 출발점 도착 시각 (주차 이동은 빼고)
            t_home = sim.t
        if check and ex.finished and ex.check is None:
            ex.step(sess.maps["slam"], sess.pose["slam"], s, sim.t, suspects=sus, confirmed=conf)   # 탐색이 끝나도 남은 의심 위치 확인
        cmd = {"lin": c.lin, "ang": c.ang}
        sess.overlay = ex
        for _ in range(2):                       # 라이다 10 Hz, 물리 20 Hz
            sim.move(cmd["lin"], cmd["ang"], dt / 2)
        if corridor is not None:
            gx0, gy0, gx1, gy1 = CORRIDOR_GOAL
            if gx0 <= sim.pose[0] <= gx1 and gy0 <= sim.pose[1] <= gy1:
                t_goal = sim.t
                break                            # 통로 시나리오는 끝 방 도착이 목표 (탐색률은 안 봄)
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
           "coll_static": sim.collisions - sim.collisions_agent,          # 벽·잔해에 막힌 이동 (물체 제외)
           "t90": next((t for t, _, c in sess.timeline if c >= 0.9), float("nan")),   # 탐색률 90 % 도달 시각 (10초 단위)
           **({"corridor": corridor, "t_goal": t_goal} if corridor is not None else {}),
           **({f"low_{k}": v for k, v in sess.low.score(sim.gt_low(), world).items()} if depth and sess.low is not None and sim.low is not None else {}),
           **ex.stats, **getattr(ex.follower, "stats", {})}
    for k, v in perr.items():
        if v:
            a = np.array(v)
            if k != "gyro":
                res[f"{k}_rmse"] = float(np.sqrt((a[:, 0] ** 2).mean()))
            res[f"{k}_yaw_rmse"] = float(np.sqrt((a[:, 1] ** 2).mean()))
    if slip is not None:
        res["slip_time"] = sim.slip_time
        res["series"] = {k: [round(e[0], 3) for e in v] for k, v in perr.items() if v and k != "gyro"}   # 스캔마다 위치 오차 (그래프용)
        if sess.ekf is not None:
            res.update(ekf_updates=sess.ekf.stats["updates"], ekf_rejected=sess.ekf.stats["rejected"], ekf_bias=sess.ekf.bias)
        log.info("슬립 모델%s: 미끄러운 구역 주행 %.0f초. 위치 RMSE 주행 기록 %.2f m / 엔코더+자이로 %.2f m / 스캔 정합 %.2f m, "
                 "방향 RMSE 주행 기록 %.1f° / 엔코더+자이로 %.1f° / 스캔 정합 %.1f°", " + EKF" if ekf else "",
                 sim.slip_time, res["odom_rmse"], res["fused_rmse"], res["slam_rmse"], res["odom_yaw_rmse"], res["fused_yaw_rmse"], res["slam_yaw_rmse"])
    if rth:
        res.update(rth_reason=ex.rth_reason, home_how=ex.home_how, t_return=ex._t_return, eta=ex.home_eta, t_home=t_home, home=ex.mode in ("park", "home"),
                   home_err=float(np.hypot(*(sim.pose[:2] - start_xy))),           # 정답 위치로 잰 출발점과의 거리 (채점용)
                   park_how=ex.park_how,
                   park_err=float(np.hypot(*(sim.pose[:2] - start_xy - np.asarray(park, float)))) if park is not None else None,
                   return_dist=(sess.distance - rth_d0) if rth_d0 is not None else None,
                   in_time=(t_home is not None and (mission_time is None or t_home <= mission_time)))
        log.info("출발점 복귀: 이유 %s, 시작 %s초, 도착 %s초, 복귀 주행 %s m, 정답 기준 출발점과 거리 %.2f m%s", ex.rth_reason,
                 f"{ex._t_return:.0f}" if ex._t_return is not None else "-", f"{t_home:.0f}" if t_home is not None else "-",
                 f"{res['return_dist']:.0f}" if res["return_dist"] is not None else "-", res["home_err"],
                 f", 한도 {mission_time:.0f}초 {'안' if res['in_time'] else '넘김'}" if mission_time else "")
    if people:
        ev = sess.locator.evaluate(40)
        ft = sorted(t for t in ev["found_t"].values() if t is not None)
        res.update(people=ev["people"], found=len(ft), found_600=sum(t <= 600 for t in ft), false_conf=len(ev["false_t"]),
                   mean_find=float(np.mean([min(t, seconds) if t is not None else seconds for t in ev["found_t"].values()])),
                   last_find=ft[-1] if ft else float("nan"))
        if rth and ex._t_return is not None:      # 복귀 시작 때 기준 (복귀 중 발견은 뺌): 일찍 복귀 판단용 (2026-12-21)
            res.update(found_ret=sum(t <= ex._t_return for t in ft), false_ret=sum(t <= ex._t_return for t in ev["false_t"]))
    log.info("2D 시뮬 끝 [%s seed %d]: %.0f초 (실제 %.0f초), %s, 막힌 이동 %d번, 물체 접촉 %d번 (로봇이 다가감 %d), 물체 최소 간격 %.2f m\n%s\n"
             "탐색률 (정답 빈 칸 중 관측): 정답 위치 지도 %.1f%%, 스캔 정합 지도 %.1f%%",
             local, seed, sim.t, wall, ("출발점 복귀 (" + str(ex.rth_reason) + ")" if ex.mode == "home" else "탐색 완료" if ex.end == "done" else "중단 (막힘)") if ex.finished else "시간 끝",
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
    ap.add_argument("--people", action="store_true", help="조난자 8명 + 거짓 탐지 잔해 8개, 카메라 탐지 모델 (임무 지표)")
    ap.add_argument("--check", action="store_true", help="의심 탐지를 다가가 확인 (--people과 같이)")
    ap.add_argument("--slip", nargs="?", type=int, const=6, default=None, metavar="N",
                    help="궤도 슬립 모델 + IMU, 미끄러운 구역 N개 (기본 6, 0 = 구역 없음)")
    ap.add_argument("--ekf", action="store_true", help="엔코더 + 자이로 EKF 예측을 스캔 정합에 (--slip과 같이)")
    ap.add_argument("--verify", action="store_true", help="확인할 때 바라보는 동안 잡힌 비율로 판정, 낮으면 그 자리는 재확인 통과해야 확정 (--check와 같이)")
    ap.add_argument("--rth", action="store_true", help="출발점 복귀 (모든 생존자 확정 / 시간 한도 / 탐색 끝)")
    ap.add_argument("--mission-time", type=float, default=None, help="임무 시간 한도 (초, --rth와 같이)")
    ap.add_argument("--expected", type=int, default=None, help="신고된 요구조자 수 (기본: --people이면 실제 인원)")
    ap.add_argument("--park", type=float, nargs=2, default=None, metavar=("DX", "DY"), help="복귀 뒤 출발점 기준 이 위치로 옮겨 주차 (--rth와 같이)")
    ap.add_argument("--corridor", type=float, default=None, metavar="W", help="좁은 통로 세계 (폭 W m, 모퉁이 2개), 끝 방 도착 시각 t_goal")
    ap.add_argument("--deep-retry", action="store_true", help="와서 봤는데도 남은 경계를 경계 쪽 칸으로 한 번 더 (모퉁이 너머 보기)")
    a = ap.parse_args()
    setup_logging("INFO")
    if a.compare:
        compare(a.seeds, a.seconds, not a.no_agents)
    else:
        run(a.seconds, a.seed, local=a.local, agents=not a.no_agents, low=a.low, depth=a.depth, people=a.people, check=a.check, verify=a.verify, slip=a.slip, ekf=a.ekf,
            rth=a.rth, mission_time=a.mission_time, expected=a.expected, park=a.park, corridor=a.corridor, deep_retry=a.deep_retry)
