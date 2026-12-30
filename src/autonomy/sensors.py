"""라이다·주행 기록 패킷과 평가용 정답 격자, 녹화·재생.

Unity(LidarSensor.cs) → Python 센서 패킷 (payload[0] == 2 다음, little-endian):
    uint32 seq | float64 t | float32 odom x, y, θ | float32 gt x, y, θ
    | float32 angle_min, angle_inc, range_max | uint16 n | float32 ranges[n]   (0 = 반사 없음)

좌표계: 지도 x = Unity x, 지도 y = Unity z, θ = x축에서 반시계 (라디안).
정답(gt) 위치와 정답 격자는 평가에만 쓴다 — 자율주행 알고리즘의 입력이 아니다.

녹화 파일 (*.sarlog): [uint8 kind][uint32 little-endian 길이 N][N바이트]
    kind 2 = 센서 패킷 본문, kind 1 = 이벤트 JSON (gt_grid · gt_people · frame_meta), kind 3 = 탐지 결과 JSON (Python이 기록)
"""

from __future__ import annotations

import base64
import json
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import BinaryIO, Iterator

import numpy as np

_HEADER = struct.Struct("<Id3f3f3fH")   # seq, t, odom(3), gt(3), angle_min, angle_inc, range_max, n


@dataclass
class Scan:
    seq: int
    t: float
    odom: np.ndarray        # (x, y, θ) — 노이즈가 쌓인 주행 기록
    gt: np.ndarray          # (x, y, θ) — 정답 (평가용)
    angle_min: float
    angle_inc: float
    range_max: float
    ranges: np.ndarray      # (n,) float32, 0 = 반사 없음
    imu: np.ndarray | None = None   # (k, 3) [t, gyro_z rad/s, acc_x m/s²] 지난 스캔 뒤 IMU 샘플 (t는 스캔 시각 기준 절대 시각). 없으면 None
    imu_dt: np.ndarray | None = None   # (k,) 샘플마다 실제로 잰 시간 (s). 끝이 스캔 시각보다 0~50 ms 앞설 수 있음 (Unity가 덜 찬 조각을 다음 패킷에 보냄)

    @property
    def angles(self) -> np.ndarray:
        """로봇 기준 빔 각도 (라디안)."""
        return self.angle_min + self.angle_inc * np.arange(len(self.ranges), dtype=np.float32)

    @classmethod
    def parse(cls, body: bytes | memoryview) -> "Scan":
        seq, t, ox, oy, oth, gx, gy, gth, amin, ainc, rmax, n = _HEADER.unpack_from(body, 0)
        ranges = np.frombuffer(body, dtype="<f4", count=n, offset=_HEADER.size).astype(np.float32)
        imu = imu_dt = None
        off = _HEADER.size + 4 * n
        if len(body) >= off + 2:                     # 2026-12-07 추가 꼬리: uint16 k | (float32 dt, gyro, acc)[k] (옛 녹화에는 없음)
            (k,) = struct.unpack_from("<H", body, off)
            raw = np.frombuffer(body, dtype="<f4", count=3 * k, offset=off + 2).reshape(k, 3).astype(np.float64)
            imu, imu_dt = raw.copy(), raw[:, 0]
            imu[:, 0] = t - (np.cumsum(raw[::-1, 0])[::-1] - raw[:, 0])     # 마지막 샘플 = 스캔 시각, 앞 샘플은 dt만큼씩 앞
        return cls(seq, t, np.array([ox, oy, oth]), np.array([gx, gy, gth]), amin, ainc, rmax, ranges, imu, imu_dt)


@dataclass
class GtGrid:
    """평가용 정답 장애물 격자 (라이다 높이에서 장애물이 있는 칸 = 1)."""
    origin: np.ndarray      # 격자 (0, 0) 칸의 모서리 (x, y)
    cell: float
    occ: np.ndarray         # (h, w) uint8, 행 = y, 열 = x
    z: float

    @classmethod
    def from_event(cls, ev: dict) -> "GtGrid":
        w, h = int(ev["w"]), int(ev["h"])
        occ = np.frombuffer(base64.b64decode(ev["occ"]), dtype=np.uint8).reshape(h, w).copy()
        return cls(np.array(ev["min"], dtype=float), float(ev["cell"]), occ, float(ev.get("z", 0.0)))


@dataclass
class GtLow:
    """평가용 정답: 라이다에는 안 보이지만 차체가 걸리는 낮은 장애물(바닥에서 z_block~라이다 높이)이 있는 칸 = 1.
    GtGrid와 일부러 다른 클래스 (녹화를 읽는 쪽이 정답 라이다 격자와 헷갈려 덮어쓰지 않게)."""
    origin: np.ndarray
    cell: float
    occ: np.ndarray         # (h, w) uint8

    @classmethod
    def from_event(cls, ev: dict) -> "GtLow":
        w, h = int(ev["w"]), int(ev["h"])
        occ = np.frombuffer(base64.b64decode(ev["occ"]), dtype=np.uint8).reshape(h, w).copy()
        return cls(np.array(ev["min"], dtype=float), float(ev["cell"]), occ)


@dataclass
class FrameMeta:
    """프레임 한 장을 찍은 순간의 카메라 (Unity FrameStreamer.SendFrameMeta). 탐지 박스를 지도 좌표로 바꾸는 데 쓴다."""
    id: int
    t: float            # 라이다 패킷과 같은 시계
    fov: float          # 세로 시야각 (도)
    w: int
    h: int
    fwd: float          # 카메라의 로봇 기준 위치: 앞 (m)
    left: float         # 왼쪽 (m)
    cy: float           # 카메라 월드 높이
    ry: float           # 로봇 원점 월드 높이
    pitch: float        # 아래로 숙인 각 (도)
    yaw: float          # 로봇 정면에서 왼쪽으로 돌아간 각 (도)

    @classmethod
    def from_event(cls, ev: dict) -> "FrameMeta":
        return cls(int(ev["id"]), float(ev["t"]), float(ev["fov"]), int(ev["w"]), int(ev["h"]), float(ev["fwd"]),
                   float(ev["left"]), float(ev["cy"]), float(ev["ry"]), float(ev["pitch"]), float(ev["yaw"]))


@dataclass
class GtPeople:
    """평가용 실제 조난자 위치 (알고리즘 입력이 아님)."""
    names: list
    xy: np.ndarray      # (n, 2) 지도 좌표

    @classmethod
    def from_event(cls, ev: dict) -> "GtPeople":
        ps = ev.get("people", [])
        return cls([p["name"] for p in ps], np.array([[p["x"], p["y"]] for p in ps], dtype=float).reshape(-1, 2))


@dataclass
class DepthFrame:
    """앞쪽·뒤쪽 깊이 카메라 한 장 (Unity DepthSensor.cs, 이벤트 JSON). 라이다 스캔 직후 같은 seq로 온다.

    depth: (h, w) float32, 광축 방향 거리(z-depth, m), 0 = 반사 없음. 첫 행이 위.
    카메라 자세는 로봇 기준: 앞 fwd m, 왼쪽 left m, 바닥에서 height m, 아래로 pitch도 숙임. 가로·세로 시야각 hfov·vfov(도).
    """
    seq: int
    t: float
    hfov: float
    vfov: float
    pitch: float
    fwd: float
    left: float
    height: float
    rmax: float
    depth: np.ndarray
    yaw: float = 0.0        # 광축이 로봇 정면에서 왼쪽으로 돌아간 각 (도). 180 = 후방 고정 카메라 (2026-12-30~, 옛 녹화엔 없음)

    @property
    def rear(self) -> bool:
        return abs(self.yaw) > 90.0

    @classmethod
    def from_event(cls, ev: dict) -> "DepthFrame":
        w, h = int(ev["w"]), int(ev["h"])
        mm = np.frombuffer(base64.b64decode(ev["d"]), dtype="<u2").reshape(h, w)
        return cls(int(ev["seq"]), float(ev["t"]), float(ev["hfov"]), float(ev["vfov"]), float(ev["pitch"]), float(ev["fwd"]),
                   float(ev["left"]), float(ev["height"]), float(ev["rmax"]), mm.astype(np.float32) / 1000.0, float(ev.get("yaw", 0.0)))

    def to_event(self) -> dict:
        h, w = self.depth.shape
        mm = np.clip(np.round(self.depth * 1000.0), 0, 65535).astype("<u2")
        return {"type": "depth", "seq": self.seq, "t": round(self.t, 3), "w": w, "h": h, "hfov": self.hfov, "vfov": self.vfov,
                "pitch": self.pitch, "fwd": self.fwd, "left": self.left, "height": self.height, "rmax": self.rmax, "yaw": self.yaw,
                "d": base64.b64encode(mm.tobytes()).decode("ascii")}


@dataclass
class Dets:
    """한 프레임의 YOLO 탐지 (id = FrameMeta.id). boxes: (n, 5) x1, y1, x2, y2, conf (픽셀)."""
    id: int
    boxes: np.ndarray

    def to_json(self) -> bytes:
        return json.dumps({"id": self.id, "dets": np.round(self.boxes, 1).tolist()}, separators=(",", ":")).encode()

    @classmethod
    def from_json(cls, body: bytes) -> "Dets":
        d = json.loads(body.decode("utf-8"))
        return cls(int(d["id"]), np.array(d["dets"], dtype=float).reshape(-1, 5))


# ── 녹화·재생 ──────────────────────────────────────────
KIND_EVENT, KIND_SCAN, KIND_DETS = 1, 2, 3


class Recorder:
    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._f: BinaryIO = open(path, "wb")
        self.count = 0

    def write(self, kind: int, body: bytes) -> None:
        self._f.write(struct.pack("<BI", kind, len(body)))
        self._f.write(body)
        self.count += 1
        if self.count % 50 == 0:
            self._f.flush()

    def close(self) -> None:
        self._f.close()


def read_recording(path: Path) -> Iterator[Scan | GtGrid | GtLow | DepthFrame | FrameMeta | GtPeople | Dets]:
    """녹화 파일을 순서대로 읽는다 (Scan · GtGrid · FrameMeta · GtPeople · Dets)."""
    with open(path, "rb") as f:
        while True:
            head = f.read(5)
            if len(head) < 5:
                return
            kind, n = struct.unpack("<BI", head)
            body = f.read(n)
            if len(body) < n:
                return                                  # 녹화 중 잘린 마지막 레코드
            if kind == KIND_SCAN:
                yield Scan.parse(body)
            elif kind == KIND_EVENT:
                ev = json.loads(body.decode("utf-8"))
                if ev.get("type") == "gt_grid":
                    yield GtGrid.from_event(ev)
                elif ev.get("type") == "gt_people":
                    yield GtPeople.from_event(ev)
                elif ev.get("type") == "frame_meta":
                    yield FrameMeta.from_event(ev)
                elif ev.get("type") == "depth":
                    yield DepthFrame.from_event(ev)
                elif ev.get("type") == "gt_low":
                    yield GtLow.from_event(ev)
            elif kind == KIND_DETS:
                yield Dets.from_json(body)
