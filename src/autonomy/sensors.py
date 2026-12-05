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

    @property
    def angles(self) -> np.ndarray:
        """로봇 기준 빔 각도 (라디안)."""
        return self.angle_min + self.angle_inc * np.arange(len(self.ranges), dtype=np.float32)

    @classmethod
    def parse(cls, body: bytes | memoryview) -> "Scan":
        seq, t, ox, oy, oth, gx, gy, gth, amin, ainc, rmax, n = _HEADER.unpack_from(body, 0)
        ranges = np.frombuffer(body, dtype="<f4", count=n, offset=_HEADER.size).astype(np.float32)
        return cls(seq, t, np.array([ox, oy, oth]), np.array([gx, gy, gth]), amin, ainc, rmax, ranges)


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


def read_recording(path: Path) -> Iterator[Scan | GtGrid | FrameMeta | GtPeople | Dets]:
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
            elif kind == KIND_DETS:
                yield Dets.from_json(body)
