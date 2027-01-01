"""실시간 자율주행 노드: Unity 센서 패킷을 받아 지도를 만들고, 녹화하고, 주기적으로 그림·지표를 남긴다.

탐지 파이프라인과 같은 Unity 연결(UnitySource)을 쓰되, 별도 스레드에서 돈다 (탐지 속도에 영향 없게).
    logs/autonomy/live.png          5초마다 갱신되는 지도 (왼쪽: 정답 위치, 오른쪽: 주행 기록 위치)
    logs/autonomy/run_*.sarlog      센서 녹화 — python main.py map --replay 로 Unity 없이 다시 실험
"""

from __future__ import annotations

import json
import logging
import threading
import time
from datetime import datetime

from ..config import AUTONOMY_DIR
from . import viz
from .explore import Explorer
from .mapping import MappingSession
from collections import deque

from .sensors import KIND_DETS, KIND_EVENT, KIND_SCAN, DepthFrame, Dets, FrameMeta, GtGrid, GtLow, GtPeople, Recorder, Scan

log = logging.getLogger("sar_vision.autonomy")


class AutonomyNode:
    def __init__(self, source, cell: float = 0.5, record: bool = True, drive: bool = False, local: str = "dwa", survivor_check: str = "off",
                 png_every: float = 5.0, report_every: float = 30.0, ekf: bool = False, rth: bool = False,
                 mission_time: float | None = None, expected_survivors: int | None = None, park_xy: str = "", dyn_cell: float = 0.0, move_win: float = 0.0, field_every: int = 10, gyro_tail: bool = False,
                 start_still: bool = False, triangulate: bool = False, collision_guard: bool = False, late_check: bool = False):
        self.drive = drive
        self.late_check = late_check
        self.collision_guard = collision_guard
        self.rth, self.mission_time, self.expected_survivors = rth, mission_time, expected_survivors
        self.park_xy = [float(v) for v in park_xy.split(",")] if park_xy.strip() else None
        self.ekf = ekf
        self.gyro_tail = gyro_tail
        self.start_still = start_still
        self.matcher_kwargs = {"dyn_cell": dyn_cell, "move_win": move_win, "field_every": field_every}         # 0 = 끔 (slam.py)
        self.locator_kwargs = {"triangulate": triangulate}      # 지평선 위 박스의 방향 교차 (localize.py)
        self.local = local
        self.survivor_check = survivor_check
        self.explorer: Explorer | None = None
        self.home_at: float | None = None                   # 출발점에 도착(임무 끝)한 시각 (time.monotonic, 파이프라인이 종료 판단에 씀)
        self.source = source
        self.cell = cell
        self.record = record
        self.png_every, self.report_every = png_every, report_every
        self.session = MappingSession(cell, ekf=ekf, matcher_kwargs=self.matcher_kwargs, locator_kwargs=self.locator_kwargs, gyro_tail=self.gyro_tail, start_still=self.start_still)
        self.recorder: Recorder | None = None
        self._dets_in: deque[Dets] = deque(maxlen=200)      # 탐지 스레드(파이프라인)가 넣고 노드 스레드가 꺼냄
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="autonomy")
        self.errors = 0                                     # 처리 중 예외 수 (노드는 죽지 않고 계속)
        self._t_err: dict[str, float] = {}                  # 곳별 마지막 예외 로그 시각 (같은 예외로 로그가 넘치지 않게)

    def _error(self, where: str) -> None:
        """예외를 세고, 곳마다 10초에 한 번만 스택까지 로그 (except 블록 안에서 호출)."""
        self.errors += 1
        now = time.monotonic()
        if now - self._t_err.get(where, -1e9) >= 10.0:
            self._t_err[where] = now
            log.exception("자율주행 노드 예외 (%s, 누적 %d번) — 노드는 계속 돎", where, self.errors)

    def on_detections(self, frame_id: int, boxes) -> None:
        """파이프라인 스레드에서 호출: 한 프레임의 YOLO 탐지 (boxes: [(x1, y1, x2, y2, conf), ...])."""
        import numpy as np
        self._dets_in.append(Dets(int(frame_id), np.array(boxes, dtype=float).reshape(-1, 5)))

    def start(self) -> None:
        self._thread.start()
        log.info("자율주행 노드 시작: 지도 %s/live.png", AUTONOMY_DIR)

    def stop(self, release: bool = True) -> None:
        """release=False: 임무 끝(출발점 도착)으로 종료 → 정지만 보내고 제어는 반납하지 않음.
        반납하면 Unity가 자체 탐색으로 다시 움직이고, 안 하면 명령이 끊긴 채(cmdTimeout) 그 자리에 정지해 있음."""
        self._stop.set()
        if self._thread.ident is not None:     # start() 전에 멈춘 경우 join은 RuntimeError
            self._thread.join(timeout=3)
        if self.explorer:
            if release:
                self.explorer.stop()                # 로봇 정지 + 제어 반납 (Unity 자체 탐색으로)
            else:
                self.source.send_json({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})
        self._finish()

    def _new_run(self) -> None:
        """Unity가 새로 접속(= 새 Play)하면 지도와 녹화를 새로 시작."""
        self._finish()
        self.home_at = None
        self.session = MappingSession(self.cell, ekf=self.ekf, matcher_kwargs=self.matcher_kwargs, locator_kwargs=self.locator_kwargs, gyro_tail=self.gyro_tail, start_still=self.start_still)
        if self.start_still:
            log.info("로봇이 도는 동안은 지도 시작을 미룸")
        if self.gyro_tail:
            log.info("스캔 직전 빠진 자이로 조각을 채움 (EKF %s)", "켬" if self.ekf else "꺼짐 → 효과 없음")
        if self.matcher_kwargs["dyn_cell"] > 0:
            log.info("움직이는 점을 스캔 정합에서 뺌: 빈 칸 격자 %.2f m", self.matcher_kwargs["dyn_cell"])
        if self.matcher_kwargs["move_win"] > 0:
            log.info("움직이는 물체의 점을 스캔 정합에서 뺌: %.1f초 전 스캔과 비교", self.matcher_kwargs["move_win"])
        if self.drive:
            self.explorer = Explorer(self.source.send_json, local=self.local)
            self.explorer.survivors = self.session.locator.map       # 생존자 확인 판정용 (check_enabled·verify가 켜졌을 때만 씀)
            self.explorer.check_enabled = self.survivor_check in ("check", "verify")
            self.explorer.verify = self.survivor_check == "verify"
            self.explorer.guard_enabled = self.collision_guard
            self.explorer.late_check = self.late_check
            self.explorer.rth, self.explorer.mission_time = self.rth, self.mission_time
            self.explorer.expected_survivors = self.expected_survivors
            if self.rth and self.park_xy is not None:
                import numpy as np
                self.explorer.park_xy = np.array(self.park_xy, float)
            if self.rth:
                log.info("출발점 복귀 켬: 시간 한도 %s초, 신고 인원 %s명, 끝나면 주차 %s", self.mission_time or "-", self.expected_survivors or "-",
                         self.park_xy or "안 함 (출발점에 정지)")
            log.info("경계 탐색 운전 시작: 스캔 정합 지도로 목표를 정해 로봇을 직접 운전 (지역 회피 %s)", self.local)
        if self.record:
            self.recorder = Recorder(AUTONOMY_DIR / f"run_{datetime.now():%Y%m%d_%H%M%S}.sarlog")
            log.info("센서 녹화: %s", self.recorder.path)

    def _log_mission(self, confirmed, t: float) -> None:
        ex = self.explorer
        n = ex._count_people(confirmed) if confirmed is not None else 0
        reason = {"all_found": "생존자 모두 확정", "time": "시간 한도", "explored": "탐색 끝"}.get(ex.rth_reason, ex.rth_reason)
        log.info("임무 끝: 복귀 이유 %s, %s, 주차 %s, 전체 %.0f초, 확정 %d명 (신고 %s명)", reason, ex.home_how, ex.park_how or "안 함",
                 t - ex._t_start, n, ex.expected_survivors if ex.expected_survivors is not None else "-")

    def _finish(self) -> None:
        if self.session.scans:
            try:
                log.info("지도 결과\n%s", self.session.summary())
                if self.explorer is not None:
                    log.info("탐색 통계 (%s): %s %s", self.local, self.explorer.stats, getattr(self.explorer.follower, "stats", {}))
                viz.save(AUTONOMY_DIR / "live.png", self.session.render())
            except Exception:
                self._error("마무리 요약·그림")             # 그래도 녹화는 닫음
        if self.recorder:
            self.recorder.close()
            log.info("센서 녹화 저장: %s (%d개)", self.recorder.path, self.recorder.count)
            self.recorder = None

    def _handle(self, kind: int, body: bytes) -> Scan | None:
        """센서 패킷·이벤트 하나 처리. 스캔이면 돌려줌."""
        if kind == KIND_EVENT:
            ev = json.loads(body.decode("utf-8"))
            if ev.get("type") == "gt_grid":
                self._new_run()                 # Unity는 접속할 때마다 정답 격자를 먼저 보냄
                self.session.on_gt_grid(GtGrid.from_event(ev))
            elif ev.get("type") == "gt_people":
                self.session.on_gt_people(GtPeople.from_event(ev))
            elif ev.get("type") == "frame_meta":
                self.session.on_meta(FrameMeta.from_event(ev))
            elif ev.get("type") == "gt_low":
                self.session.on_gt_low(GtLow.from_event(ev))
            elif ev.get("type") == "depth":
                f = DepthFrame.from_event(ev)
                if not f.rear:               # 후방 카메라는 화면 표시·녹화만: 주행에 쓰면 sim2d에서 탐색률이 줄고 접촉은 안 줄어듦 (worklog 12-30)
                    self.session.on_depth(f)                         # 같은 seq 스캔 바로 뒤에 옴
        elif kind == KIND_SCAN:
            scan = Scan.parse(body)
            self.session.on_scan(scan)              # 지도는 모든 스캔으로
            return scan
        return None

    def _loop(self) -> None:
        # 예외가 나도 스레드가 죽지 않게: 전에는 잘못된 패킷 하나·플래너 예외 하나로 자율주행 스레드가 조용히 끝나고
        # (데몬 스레드라 로그 파일에도 안 남음) 탐지만 계속 돌았음. 지금은 패킷·운전·그림 단위로 잡고 로그를 남긴다.
        t_png = t_rep = time.monotonic()
        while not self._stop.is_set():
            try:
                items = self.source.poll_sensors(timeout=0.5)
            except Exception:
                self._error("센서 큐 읽기")
                time.sleep(0.5)
                continue
            latest = None
            for kind, body in items:
                rec = self.recorder
                if rec:
                    try:
                        rec.write(kind, body)                   # 처리 전에 녹화 (처리에 실패한 패킷도 재생으로 재현할 수 있게)
                    except Exception:
                        self._error("녹화")
                try:
                    scan = self._handle(kind, body)
                    if self.recorder is not None and self.recorder is not rec:
                        self.recorder.write(kind, body)         # 새 주행을 연 패킷(gt_grid)은 새 녹화의 첫 항목이어야 재생에서 탐색률을 잴 수 있음
                    if scan is not None:
                        latest = scan
                except Exception:
                    self._error(f"패킷 처리 (종류 {kind})")
            while self._dets_in:                                  # 탐지 결과 (프레임 메타와 id로 짝지어 지도 좌표로)
                d = self._dets_in.popleft()
                try:
                    self.session.on_dets(d)
                    if self.recorder:
                        self.recorder.write(KIND_DETS, d.to_json())
                except Exception:
                    self._error("탐지 결과 처리")
            # 운전은 가장 최근 스캔 한 번만 (밀린 스캔마다 명령을 보내면 지난 상황으로 운전함)
            if latest is not None and self.explorer is not None and not self.session.scans:
                self.source.send_json({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})       # start_still: Unity 자체 탐색을 멈춰 세워야 지도를 시작할 수 있음
            elif latest is not None and self.explorer is not None and "slam" in self.session.maps:
                try:
                    sus, conf = self.session.locator.map.suspects(**self.explorer.suspect_kw(latest.t))       # 탐지로 만든 생존자 의심·확정 위치 (정답 아님)
                    self.explorer.step(self.session.maps["slam"], self.session.pose["slam"], latest, latest.t,
                                       low_pts=self.session.low_points(), suspects=sus, confirmed=conf, rear=self.session.take_rear())
                    self.session.overlay = self.explorer
                    if self.explorer.mode == "home" and self.home_at is None:
                        self.home_at = time.monotonic()
                        self._log_mission(conf, latest.t)
                except Exception:
                    self._error("운전")
                    self.source.send_json({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})   # 운전 계산 실패 → 정지 명령
            now = time.monotonic()
            if self.session.scans and now - t_png >= self.png_every:
                t_png = now
                try:
                    viz.save(AUTONOMY_DIR / "live.png", self.session.render())
                except Exception:                       # 그림 실패로 노드가 죽지 않게
                    self._error("지도 그림 저장")
            if self.session.scans and now - t_rep >= self.report_every:
                t_rep = now
                try:
                    log.info("자율주행 지도: %s", self.session.summary().replace("\n", " / "))
                    if self.explorer is not None:
                        tr = self.explorer.tracker
                        log.info("탐색 통계 (%s): %s %s, 움직이는 물체 %d개, 노드 예외 %d번", self.local, self.explorer.stats,
                                 getattr(self.explorer.follower, "stats", {}), len(tr.moving()) if tr else 0, self.errors)
                except Exception:
                    self._error("주기 보고")
