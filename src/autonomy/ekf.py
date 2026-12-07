"""EKF 위치 추정: 엔코더(전진 거리) + 자이로(회전) 예측, 스캔 정합 위치로 보정.

상태 μ = [x, y, θ, b] (지도 좌표, b = 자이로 바이어스 rad/s), 공분산 P (4×4).

    예측 (스캔마다): 엔코더 주행 기록 차이에서 전진·옆 이동 (d_fwd, d_lat)만 쓰고, 회전은 자이로 Σ(g − b)·dt.
        궤도형(스키드 스티어)은 제자리 회전에서 궤도가 옆으로 미끄러져 엔코더 회전량을 믿을 수 없다
        (robot_localization에서도 스키드 스티어는 휠 오도메트리 yaw 속도를 끄고 IMU yaw 속도만 쓰는 구성이 흔함).
        전진 거리 노이즈는 슬립 몫(거리의 slip_frac)을 크게 잡는다 — 미끄러운 바닥에서 엔코더는 실제보다 더 간 것으로 기록.
    보정: 스캔 정합이 성공한 스캔만 z = (x, y, θ), H = [I₃ 0]. 혁신의 마할라노비스 거리가 gate를 넘으면 버림 (정합 실패 방어).
        보정이 반복되면 θ 오차와 자이로 적분의 차이에서 b가 추정된다.

정답 위치는 쓰지 않는다. FusedOdom은 스캔 정합 없이 엔코더 + 자이로만 적분한 기준선 (EKF 예측 단계만, 바이어스 보정 없음).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .slam import compose, relative, wrap


@dataclass
class EkfParams:
    enc_sd: float = 0.03            # 엔코더 거리 노이즈 계수 (m/√m) — sim2d·LidarSensor.cs 주행 기록 노이즈와 같은 크기
    slip_frac: float = 0.15         # 전진 슬립 몫 (거리의 비율, 1σ)
    lat_frac: float = 0.05          # 옆 미끄러짐 (거리의 비율, 1σ)
    gyro_sd: float = 0.004          # 자이로 샘플당 노이즈 (rad/s)
    bias_rw: float = 2e-5           # 바이어스 랜덤 워크 (rad/s/√s)
    bias0_sd: float = 0.001         # 처음 바이어스 불확실성 (rad/s)
    meas_xy: float = 0.05           # 스캔 정합 위치 노이즈 (m)
    meas_th: float = np.radians(0.5)
    gate: float = 16.3              # χ²(3) 99.9 %


class Ekf2D:
    def __init__(self, pose: np.ndarray, p: EkfParams | None = None):
        self.p = p or EkfParams()
        self.mu = np.array([*pose, 0.0], float)
        self.P = np.diag([1e-4, 1e-4, 1e-6, self.p.bias0_sd ** 2])
        self.stats = {"updates": 0, "rejected": 0}

    @property
    def pose(self) -> np.ndarray:
        return self.mu[:3].copy()

    @property
    def bias(self) -> float:
        return float(self.mu[3])

    def predict(self, d_enc: np.ndarray, gyro: list[tuple[float, float]]) -> None:
        """d_enc: 이전 스캔 → 지금 스캔 엔코더 이동 (relative(odom_prev, odom)), gyro: [(g rad/s, dt s)]."""
        p = self.p
        x, y, th, b = self.mu
        dfw, dlat = float(d_enc[0]), float(d_enc[1])
        T = sum(dt for _, dt in gyro)
        dth = sum(g * dt for g, dt in gyro) - b * T
        thm = th + dth / 2
        c, s = np.cos(thm), np.sin(thm)
        self.mu = np.array([x + c * dfw - s * dlat, y + s * dfw + c * dlat, wrap(th + dth), b])
        # 야코비안: 상태 F, 입력 G (입력 = d_fwd, d_lat, 자이로 적분 회전)
        jx = -s * dfw - c * dlat                # ∂x/∂θm
        jy = c * dfw - s * dlat
        F = np.eye(4)
        F[0, 2], F[1, 2] = jx, jy
        F[0, 3], F[1, 3], F[2, 3] = -T / 2 * jx, -T / 2 * jy, -T
        G = np.array([[c, -s, jx / 2], [s, c, jy / 2], [0, 0, 1.0], [0, 0, 0]])
        dist = abs(dfw)
        sd_f = p.enc_sd * np.sqrt(dist) + p.slip_frac * dist
        sd_l = p.lat_frac * dist + 1e-4
        var_g = sum((p.gyro_sd * dt) ** 2 for _, dt in gyro) + 1e-10
        Q = np.zeros((4, 4))
        Q[3, 3] = p.bias_rw ** 2 * T
        self.P = F @ self.P @ F.T + G @ np.diag([sd_f ** 2, sd_l ** 2, var_g]) @ G.T + Q

    def update(self, z: np.ndarray) -> bool:
        """스캔 정합 위치로 보정. 게이트를 넘으면 False (버림)."""
        H = np.zeros((3, 4))
        H[:, :3] = np.eye(3)
        R = np.diag([self.p.meas_xy ** 2, self.p.meas_xy ** 2, self.p.meas_th ** 2])
        v = z - self.mu[:3]
        v[2] = wrap(v[2])
        S = H @ self.P @ H.T + R
        if float(v @ np.linalg.solve(S, v)) > self.p.gate:
            self.stats["rejected"] += 1
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.mu = self.mu + K @ v
        self.mu[2] = wrap(self.mu[2])
        self.P = (np.eye(4) - K @ H) @ self.P
        self.P = (self.P + self.P.T) / 2
        self.stats["updates"] += 1
        return True

    def reset_pose(self, pose: np.ndarray) -> None:
        """루프 클로저로 위치가 크게 바뀌었을 때 (바이어스·공분산은 유지)."""
        self.mu[:3] = pose


class FusedOdom:
    """스캔 정합 없는 기준선: 엔코더 전진 거리 + 자이로 회전 적분 (바이어스 보정 없음)."""

    def __init__(self, pose: np.ndarray):
        self.pose = np.array(pose, float)

    def step(self, d_enc: np.ndarray, gyro: list[tuple[float, float]]) -> np.ndarray:
        dth = sum(g * dt for g, dt in gyro)
        mid = compose(self.pose, np.array([0.0, 0.0, dth / 2]))
        self.pose = compose(mid, np.array([d_enc[0], d_enc[1], dth / 2]))
        return self.pose.copy()


def encoder_delta(odom_prev: np.ndarray, odom: np.ndarray) -> np.ndarray:
    return relative(odom_prev, odom)
