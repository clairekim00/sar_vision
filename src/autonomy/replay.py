"""센서 녹화(*.sarlog)를 재생해 지도를 다시 만들고 평가 (Unity 없이 알고리즘 실험).

    python main.py map                                  # 가장 최근 녹화
    python main.py map --replay logs/autonomy/run_20261202_150000.sarlog --cell 0.25 --every 300
"""

from __future__ import annotations

import logging
import time
from pathlib import Path

import numpy as np

from ..config import AUTONOMY_DIR
from . import viz
from .mapping import MappingSession
from .metrics import pose_error
from .sensors import DepthFrame, Dets, FrameMeta, GtGrid, GtLow, GtPeople, Scan, read_recording

log = logging.getLogger("sar_vision.autonomy")


def latest_recording() -> Path | None:
    runs = sorted(AUTONOMY_DIR.glob("run_*.sarlog"), key=lambda p: p.stat().st_mtime)
    return runs[-1] if runs else None


def run(path: Path | None = None, cell: float = 0.5, out: Path | None = None, every: int = 0, ekf: bool = False) -> MappingSession:
    path = path or latest_recording()
    if path is None or not path.exists():
        raise SystemExit(f"센서 녹화가 없습니다: {AUTONOMY_DIR}/run_*.sarlog (python main.py 로 Unity 주행 중 자동 녹화)")
    t0 = time.perf_counter()
    s = MappingSession(cell, ekf=ekf)
    perr: dict[str, list[float]] = {}            # 스캔마다 위치 오차 (시간 기준 RMSE — 제자리 회전 구간 포함)
    n_imu = 0
    for item in read_recording(path):
        if isinstance(item, GtLow):
            s.on_gt_low(item)
        elif isinstance(item, GtGrid):
            s.on_gt_grid(item)
        elif isinstance(item, DepthFrame):
            if not item.rear:            # 실주행(node.py)과 같게
                s.on_depth(item)
        elif isinstance(item, FrameMeta):
            s.on_meta(item)
        elif isinstance(item, Dets):
            s.on_dets(item)
        elif isinstance(item, GtPeople):
            s.on_gt_people(item)
        elif isinstance(item, Scan):
            s.on_scan(item)
            n_imu += 0 if item.imu is None else len(item.imu)
            for k in ("odom", "fused", "slam"):
                if k in s.pose:
                    perr.setdefault(k, []).append(pose_error(s.pose[k], item.gt)[0])
            if every and s.scans % every == 0:
                log.info("%s", s.summary().replace("\n", " / "))
    dt = time.perf_counter() - t0
    log.info("재생 %s: %d 스캔, %.1f초 (%.0f 스캔/초)\n%s", path.name, s.scans, dt, s.scans / max(dt, 1e-6), s.summary())
    for k, lst in s.err.items():
        if lst:
            tail = ", ".join(f"{d:.0f} m→{e:.2f} m" for d, e, _ in lst[:: max(1, len(lst) // 8)])
            log.info("위치 오차 [%s] (주행 거리→오차): %s", k, tail)
    rm = {k: float(np.sqrt(np.mean(np.square(v)))) for k, v in perr.items() if v}
    log.info("IMU 샘플 %d개%s. 위치 RMSE (스캔마다): %s", n_imu, ", EKF 켬" if ekf else "",
             ", ".join(f"{k} {v:.2f} m" for k, v in rm.items()))
    if s.ekf is not None:
        log.info("EKF: 보정 %d번, 거부 %d번, 자이로 바이어스 추정 %.5f rad/s", s.ekf.stats["updates"], s.ekf.stats["rejected"], s.ekf.bias)
    s.rmse = rm
    out = out or path.with_suffix(".png")
    viz.save(out, s.render())
    log.info("지도 그림: %s", out)
    return s
