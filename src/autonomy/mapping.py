"""지도 만들기 세션: 같은 라이다 스캔으로 세 장의 지도를 동시에 만들어 위치 추정 방법을 비교한다.

    - "gt"   : 정답 위치로 쌓은 지도 — 지도 쌓기 자체의 기준 (위치 오차 0일 때의 최선)
    - "odom" : 주행 기록 위치 — 위치 추정 없이 쌓으면 오차가 쌓여 벽이 번지고 겹침
    - "slam" : 스캔 정합으로 보정한 위치 (slam.py) — 정답은 쓰지 않음

실시간(node.py)과 녹화 재생(python main.py map --replay)이 같은 코드를 쓴다.
"""

from __future__ import annotations

import logging
from collections import deque

import numpy as np

from . import viz
from .depth import LowObstacleMap, contour
from .grid import OccupancyGrid
from .metrics import MapScore, coverage, pose_error, score_map
from .sensors import DepthFrame, Dets, FrameMeta, GtGrid, GtLow, GtPeople, Scan
from .localize import Locator
from .loop import LoopCloser
from .ekf import Ekf2D, EkfParams, FusedOdom
from .slam import ScanMatcher, compose, relative

log = logging.getLogger("sar_vision.autonomy")

DEFAULT_AREA = ((-105.0, -105.0), (105.0, 105.0))
STILL_GYRO = np.radians(10.0)      # rad/s, start_still: 첫 스캔 구간의 자이로가 모두 이보다 느려야 지도를 시작
LABELS = {"gt": "ground truth", "odom": "odometry", "slam": "scan matching"}


class MappingSession:
    POSES = ("gt", "odom", "slam")

    def __init__(self, cell: float = 0.5, slam: bool = True, loop: bool = True, loop_params=None, matcher_kwargs: dict | None = None,
                 locator_kwargs: dict | None = None, ekf: bool = False, ekf_params: EkfParams | None = None, gyro_tail: bool = False,
                 start_still: bool = False):
        self.cell = cell
        # EKF (ekf.py): 엔코더 + 자이로로 예측한 위치를 스캔 정합의 시작 위치로, 정합 결과로 보정. IMU 샘플이 와야 동작
        self.use_ekf = ekf and slam
        self.ekf_params = ekf_params
        self.ekf: Ekf2D | None = None
        self.fused: FusedOdom | None = None                    # 엔코더 + 자이로 적분만 (기준선, 평가용)
        self._imu_t: float | None = None
        self.gyro_tail = gyro_tail                             # True: 스캔 직전 빠진 자이로 조각을 마지막 값으로 채움 (Unity 패킷)
        self.start_still = start_still                         # True: 돌고 있으면 첫 스캔을 미룸 (정합 없는 처음 약 1초의 자이로 오차로 지도 전체가 돌아감, IMU가 있을 때만)
        self._tail = (0.0, 0.0)                                # 지난 스캔에서 미리 채운 (자이로, 시간)
        self.use_loop = loop and slam
        self.loop_params = loop_params
        self.matcher_kwargs = matcher_kwargs or {}
        self.locator = Locator(**(locator_kwargs or {}))       # YOLO 박스 → 지도 좌표 조난자 위치 (localize.py)
        self.poses_used = self.POSES if slam else ("gt", "odom")
        self.gt_grid: GtGrid | None = None
        self.maps: dict[str, OccupancyGrid] = {}
        self.matcher: ScanMatcher | None = None
        self.closer: LoopCloser | None = None              # 루프 클로저 (키프레임 + 포즈 그래프)
        self.traj: dict[str, list[np.ndarray]] = {k: [] for k in self.poses_used}
        self.pose: dict[str, np.ndarray] = {}
        # 주행 거리별 위치 오차: {"odom": [(거리 m, 오차 m, 방향 오차 도)], "slam": [...]}
        self.err: dict[str, list[tuple[float, float, float]]] = {k: [] for k in self.poses_used if k != "gt"}
        self.distance = 0.0
        self.last: Scan | None = None
        self.scans = 0
        self.origin: tuple[np.ndarray, np.ndarray] | None = None   # (첫 스캔의 정답 위치, 주행 기록 위치)
        self.overlay = None                                     # 경계 탐색 운전자 (explore.Explorer) — 스캔 정합 지도에 계획·트랙을 그림
        self.timeline: list[tuple[float, float, float]] = []   # (Unity 시각 s, 주행 m, 탐색률) 10초마다
        self._rear: np.ndarray | None = None                    # 후방 깊이 카메라의 물체 윤곽 점 (월드), 한 번 꺼내면 비움
        self.low: LowObstacleMap | None = None                  # 깊이 카메라 낮은 장애물 격자 (첫 깊이 프레임에 만듦, depth.py)
        self.gt_low: GtLow | None = None
        self._hist: deque = deque(maxlen=40)                    # (seq, 스캔 정합 위치) — 깊이 프레임을 같은 스캔의 위치에 붙임

    # ── 입력 ──
    def on_gt_grid(self, g: GtGrid) -> None:
        self.gt_grid = g
        if not self.maps:
            h, w = g.occ.shape
            self._make_maps(tuple(g.origin), (w * g.cell, h * g.cell))
        log.info("정답 격자 수신: %dx%d (%.2f m), 장애물 칸 %d", g.occ.shape[1], g.occ.shape[0], g.cell, int(g.occ.sum()))

    def on_meta(self, m: FrameMeta) -> None:
        self.locator.on_meta(m)

    def on_dets(self, d: Dets) -> None:
        self.locator.on_dets(d)

    def on_gt_people(self, g: GtPeople) -> None:
        self.locator.gt = g

    def on_gt_low(self, g: GtLow) -> None:
        self.gt_low = g
        log.info("정답 낮은 장애물 격자 수신: 칸 %d", int(g.occ.sum()))

    def on_depth(self, f: DepthFrame) -> None:
        """깊이 프레임을 같은 seq 스캔의 위치로 낮은 장애물 격자에 쌓는다 (스캔 뒤에 와야 함)."""
        if not self.maps:
            return
        key = "slam" if "slam" in self.pose else "odom"
        pose = next((p for q, p in reversed(self._hist) if q == f.seq), None)
        if pose is None:
            pose = self.pose.get(key)
        if pose is None:
            return
        if self.low is None:
            g = self.maps[key]
            self.low = LowObstacleMap(g.origin, (g.w * g.cell, g.h * g.cell))
        self.low.integrate(f, pose)
        if f.rear:
            self._rear = contour(f, pose)

    def take_rear(self) -> np.ndarray | None:
        """아직 안 쓴 후방 카메라 점 (n, 2). 같은 점을 두 번 쓰면 속도가 0으로 끌려가므로 꺼내면 비운다."""
        r, self._rear = self._rear, None
        return r

    def low_points(self) -> np.ndarray | None:
        """플래너·DWA에 줄 낮은 장애물 칸 중심 (라이다가 이미 아는 칸 제외). 깊이 카메라가 없으면 None."""
        if self.low is None:
            return None
        return self.low.points(self.maps.get("slam") or self.maps.get("odom"))

    def on_scan(self, s: Scan, imu: list[tuple[float, float, float]] | None = None) -> None:
        """imu: 지난 스캔 뒤의 IMU 샘플 [(t, gyro_z, acc_x)] — 주면 EKF·FusedOdom이 동작."""
        if imu is None and s.imu is not None:      # Unity 패킷에 실린 IMU (2026-12-07~)
            imu = [tuple(r) for r in s.imu]
        if self.start_still and self.origin is None and imu and max(abs(r[1]) for r in imu) > STILL_GYRO:
            return                                 # 아직 시작 안 함 (scans == 0, pose 없음)
        if not self.maps:
            (x0, y0), (x1, y1) = DEFAULT_AREA
            self._make_maps((x0, y0), (x1 - x0, y1 - y0))
        if self.last is not None:
            self.distance += float(np.hypot(*(s.gt[:2] - self.last.gt[:2])))
        if self.origin is None:
            # Python이 Play보다 늦게 붙으면 첫 주행 기록 위치가 실제 위치와 달라서(방향 10°만 틀려도 30 m에서 5 m) 지도가 세계 좌표와 어긋남.
            # 지도 기준을 첫 스캔의 실제 위치로 둔다 (정합 알고리즘은 정답을 쓰지 않고, 좌표계만 세계에 맞춘다)
            self.origin = (s.gt.copy(), s.odom.copy())
            if self.matcher is not None:
                self.matcher.start_pose = s.gt.copy()
        self.pose = {"gt": s.gt, "odom": compose(self.origin[0], relative(self.origin[1], s.odom))}
        prior = None
        if imu is not None:
            gyro = self._gyro_tail(s) if self.gyro_tail and s.imu_dt is not None else self._gyro(imu)
            if self.fused is None:
                self.fused = FusedOdom(self.pose["odom"])
                if self.use_ekf:
                    self.ekf = Ekf2D(self.pose["odom"], self.ekf_params)
            elif self.last is not None:
                d = relative(self.last.odom, s.odom)
                self.fused.step(d, gyro)
                if self.ekf is not None:
                    self.ekf.predict(d, gyro)
                    prior = self.ekf.pose
            self.pose["fused"] = self.fused.pose.copy()
        if self.matcher is not None:
            self.pose["slam"] = self.matcher.update(s, prior)
            if self.ekf is not None and prior is not None:
                if self.matcher.last is not None and self.matcher.last.matched:
                    self.ekf.update(self.pose["slam"])           # 바이어스 추정 (정합 위치 vs 자이로 적분 차이)
                # 위치는 늘 정합 결과에 맞춤: EKF가 위치를 따로 들고 있으면 정합과 게이트 밖으로 벌어진 뒤
                # 보정이 계속 거부돼 돌아오지 못함 (12-07 zones seed 0: 거부 220번, 위치 오차 3.5 m)
                self.ekf.reset_pose(self.pose["slam"])
            if self.closer is not None:
                self.closer.step(s)
                if self.closer.just_closed:
                    self._rebuild_slam_map()
                    self.pose["slam"] = self.matcher.pose.copy()
                    if self.ekf is not None:
                        self.ekf.reset_pose(self.pose["slam"])
        self._hist.append((s.seq, self.pose.get("slam", self.pose["odom"]).copy()))
        for k, g in self.maps.items():
            p = self.pose[k]
            g.integrate(s, p)
            tr = self.traj[k]
            if not tr or np.hypot(*(p[:2] - tr[-1][:2])) > 0.2:
                tr.append(p.copy())
        for k, lst in self.err.items():
            if not lst or self.distance - lst[-1][0] > 1.0:
                lst.append((self.distance, *pose_error(self.pose[k], s.gt)))
        if "slam" in self.pose:
            self.locator.on_scan(s, self.pose["slam"])
        if self.gt_grid is not None and (not self.timeline or s.t - self.timeline[-1][0] >= 10.0):
            self.timeline.append((s.t, self.distance, coverage(self.maps["gt"], self.gt_grid)))
        self.last = s
        self.scans += 1

    def _gyro(self, imu) -> list[tuple[float, float]]:
        """[(t, g, acc)] → [(g, dt)]. dt는 앞 샘플과의 시각 차 (첫 샘플은 다음 간격과 같다고 봄)."""
        out = []
        for t, g, _ in imu:
            if self._imu_t is not None:
                out.append((g, t - self._imu_t))
            self._imu_t = t
        return out

    def _gyro_tail(self, s: Scan) -> list[tuple[float, float]]:
        """[(g, dt)]: 받은 샘플 − 지난 스캔에서 미리 채운 조각 + 마지막 샘플 끝 ~ 이번 스캔 시각 조각 (마지막 자이로 값으로).
        _imu_t = 자이로가 덮은 마지막 시각. 샘플은 스캔보다 늦을 수 없으므로 넘으면 스캔 시각으로 당김 (접속 때 모르는 시작 시각이 몇 스캔 안에 맞춰짐)."""
        if self._imu_t is None:
            self._imu_t = s.t
            return []
        g = s.imu[:, 1]
        self._imu_t = min(self._imu_t + float(s.imu_dt.sum()), s.t)
        g0, dt0 = self._tail
        self._tail = (float(g[-1]) if len(g) else g0, s.t - self._imu_t)
        return [*zip(g.tolist(), s.imu_dt.tolist()), (g0, -dt0), self._tail]

    def _make_maps(self, origin, size) -> None:
        self.maps = {k: OccupancyGrid(origin, size, self.cell) for k in self.poses_used}
        if "slam" in self.poses_used:
            self.matcher = ScanMatcher(origin, size, **self.matcher_kwargs)
            if self.use_loop:
                self.closer = LoopCloser(self.matcher, self.loop_params)

    def _rebuild_slam_map(self) -> None:
        """루프 클로저로 키프레임 위치가 바뀌면 스캔 정합 점유 격자와 궤적을 보정된 위치로 다시 만든다."""
        old = self.maps["slam"]
        g = OccupancyGrid(old.origin, (old.w * old.cell, old.h * old.cell), old.cell)
        kfs = self.closer.kfs
        stride = max(1, len(kfs) // 250)         # 키프레임이 많아져도 재구성 시간(실시간 주행 멈칫)을 약 0.5초 안으로
        for k in kfs[::stride] + ([kfs[-1]] if (len(kfs) - 1) % stride else []):
            g.integrate(k.scan, k.pose)
        self.maps["slam"] = g
        self.traj["slam"] = [k.pose.copy() for k in self.closer.kfs]

    # ── 결과 ──
    def scores(self) -> dict[str, MapScore]:
        if self.gt_grid is None:
            return {}
        return {k: score_map(g, self.gt_grid) for k, g in self.maps.items()}

    def error_stats(self, k: str) -> tuple[float, float, float]:
        """(지금 오차 m, 평균 오차 m, 최대 오차 m)."""
        e = np.array([x[1] for x in self.err.get(k, [])] or [0.0])
        now = pose_error(self.pose[k], self.last.gt)[0] if self.last is not None and k in self.pose else 0.0
        return now, float(e.mean()), float(e.max())

    def keyframe_error(self) -> tuple[float, float] | None:
        """키프레임 위치 오차 (평균 m, 최대 m) — 루프 클로저가 과거 위치까지 고친 결과를 평가 (정답은 평가에만 사용)."""
        if self.closer is None or not self.closer.kfs:
            return None
        e = np.array([pose_error(k.pose, k.scan.gt)[0] for k in self.closer.kfs])
        return float(e.mean()), float(e.max())

    def summary(self) -> str:
        lines = [f"스캔 {self.scans}개, 주행 {self.distance:.0f} m"]
        if self.gt_grid is not None and self.maps:
            t0 = self.timeline[0][0] if self.timeline else 0.0
            lines[0] += (f", 탐색률 {coverage(self.maps['gt'], self.gt_grid):.1%}"
                         f" ({(self.last.t - t0) if self.last else 0:.0f}초)")
        if self.last is not None:
            for k in self.err:
                d, a = pose_error(self.pose[k], self.last.gt)
                _, mean, mx = self.error_stats(k)
                lines.append(f"  위치[{k:4}] 지금 {d:.2f} m / {a:.1f}°, 평균 {mean:.2f} m, 최대 {mx:.2f} m")
        if self.matcher is not None:
            st = self.matcher.stats
            lines.append(f"  스캔 정합: 성공 {st['matched']}, 건너뜀 {st['skipped']}")
        if self.closer is not None:
            cs = self.closer.stats
            ke = self.keyframe_error()
            lines.append(f"  루프 클로저: 키프레임 {len(self.closer.kfs)}, 시도 {cs['tries']}, 성공 {cs['accepted']}, 실패 {cs['rejected']}"
                         + (f", 키프레임 오차 평균 {ke[0]:.2f} m / 최대 {ke[1]:.2f} m" if ke else ""))
        for k, sc in self.scores().items():
            lines.append(f"  지도[{k:4}] {sc}")
        if self.locator.stats["observations"]:
            lines.append(self.locator.summary())
        if self.low is not None:
            line = f"  낮은 장애물(깊이 카메라): 프레임 {self.low.stats.frames}, 표시 칸 {int(self.low.mask().sum())}"
            if self.gt_low is not None:
                sc = self.low.score(self.gt_low, self.gt_grid)
                line += f", 정답 대비 재현율 {sc['recall']:.0%} 정밀도 {sc['precision']:.0%}"
            lines.append(line)
        return "\n".join(lines)

    def render(self) -> np.ndarray:
        imgs = []
        scores = self.scores()
        for k, g in self.maps.items():
            last = (self.last, self.pose[k]) if self.last is not None else None
            sc = scores.get(k)
            title = f"{LABELS[k]}  scans={self.scans}  dist={self.distance:.0f} m"
            if k != "gt" and self.last is not None:
                d, a = pose_error(self.pose[k], self.last.gt)
                _, mean, mx = self.error_stats(k)
                title += f" | pose err {d:.2f} m / {a:.1f} deg  (mean {mean:.2f}, max {mx:.2f})"
            else:
                title += " | reference"
            if sc:
                title += f" | known {sc.known_m2:,.0f} m2  occ P {sc.occ_precision:.0%} R {sc.occ_recall:.0%}  free {sc.free_accuracy:.0%}"
            imgs.append(viz.render(g, self.gt_grid, self.traj["gt"], self.traj[k] if k != "gt" else None, last, title=title,
                                   plan=self.overlay if k == "slam" else None,
                                   low=self.low_points() if k == "slam" else None, low_cell=self.low.cell if self.low else 0.25))
        if not imgs:
            return np.zeros((10, 10, 3), np.uint8)
        h = max(i.shape[0] for i in imgs)
        imgs = [np.pad(i, ((0, h - i.shape[0]), (0, 4), (0, 0)), constant_values=255) for i in imgs]
        return np.concatenate(imgs, axis=1)
