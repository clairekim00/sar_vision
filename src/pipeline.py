"""입력 → YOLO 탐지 → (Unity로 결과 전송) → 생존자 확정 이벤트 처리 → 구조대 알림·기록.

흐름 (Unity 입력일 때):
    Unity 로봇 카메라 프레임 ──▶ Detector ──▶ Unity로 탐지 박스 전송 (화면 표시·위치 계산)
    Unity: 같은 자리에서 여러 번 탐지되면 survivor_confirmed 이벤트 ──▶ 이 모듈
        → 스냅샷 저장 (captures/survivor_###_*.jpg)
        → 구조대 알림 전송 (RescueNotifier: logs/rescue_alerts.jsonl, logs/survivors.csv)
        → Unity로 alert_ack ──▶ Unity: 구조대(구급차) 출동

단독 실행:
    python -m src.pipeline                    # 기본 입력(unity)
    python -m src.pipeline --source data/videos/a.mp4 --seconds 30
"""

from __future__ import annotations

import csv
import json
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime

import cv2
import numpy as np

from src.config import CAPTURES_DIR, LOGS_DIR, Settings, ensure_dirs, get_logger
from src.detector import Detection, Detector, draw_detections
from src.video_source import UnitySource, VideoSource, open_source

log = get_logger(__name__)


@dataclass
class SurvivorAlert:
    survivor_id: int
    lat: float
    lon: float
    conf: float
    x: float = 0.0
    z: float = 0.0
    hits: int = 0
    snapshot: str = ""
    time: str = ""
    gt_dist: float = -1.0      # 시뮬레이션 검증: 실제 조난자까지 거리 (Unity가 계산, 판단에는 안 씀)


class RescueNotifier:
    """구조대에 생존자 위치를 알린다.

    지금은 시뮬레이션이라 파일로 기록한다 (logs/rescue_alerts.jsonl = 구조대가 받는 메시지,
    logs/survivors.csv = 발견 목록). 실제 시스템에서는 send()만 HTTP/MQTT/무전 연동으로 바꾸면 된다.
    """

    CSV_FIELDS = ["time", "survivor_id", "lat", "lon", "conf", "x", "z", "hits", "snapshot", "gt_dist"]

    def __init__(self):
        self.jsonl = LOGS_DIR / "rescue_alerts.jsonl"
        self.csv = LOGS_DIR / "survivors.csv"

    def send(self, alert: SurvivorAlert) -> None:
        row = alert.__dict__
        with self.jsonl.open("a", encoding="utf-8") as f:
            f.write(json.dumps({"type": "SURVIVOR_FOUND", **row}, ensure_ascii=False) + "\n")
        new = not self.csv.exists()
        with self.csv.open("a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=self.CSV_FIELDS)
            if new:
                w.writeheader()
            w.writerow({k: row[k] for k in self.CSV_FIELDS})
        log.warning("🚨 생존자 #%d 발견 → 구조대에 위치 전송: %.6f, %.6f (신뢰도 %.2f)",
                    alert.survivor_id, alert.lat, alert.lon, alert.conf)


class Pipeline:
    def __init__(self, settings: Settings | None = None, source: VideoSource | None = None):
        ensure_dirs()
        self.settings = settings or Settings.from_env()
        self.source = source or open_source(self.settings.source)
        self.detector = Detector(self.settings)
        self.notifier = RescueNotifier()
        self.is_unity = isinstance(self.source, UnitySource)

        # 스냅샷용: 사람이 탐지된 최근 프레임 (frame_id, frame, dets)
        self._recent: deque[tuple[int, np.ndarray, list[Detection]]] = deque(maxlen=30)
        self._last_capture = 0.0
        self.stats = {"frames": 0, "frames_with_person": 0, "survivors": 0}

        # 자율주행: 같은 Unity 연결로 오는 라이다·주행 기록으로 지도 만들기 (별도 스레드)
        self.autonomy = None
        if self.is_unity and self.settings.autonomy:
            from .autonomy.node import AutonomyNode
            self.autonomy = AutonomyNode(self.source, cell=self.settings.map_cell, ekf=self.settings.ekf, dyn_cell=self.settings.dyn_cell, move_win=self.settings.move_win, field_every=self.settings.field_every, gyro_tail=self.settings.gyro_tail,
                                         start_still=self.settings.start_still, triangulate=self.settings.triangulate, collision_guard=self.settings.collision_guard, late_check=self.settings.late_check,
                                         record=self.settings.record_sensors,
                                         drive=self.settings.drive, local=self.settings.local_planner,
                                         survivor_check=self.settings.survivor_check, rth=self.settings.rth,
                                         mission_time=self.settings.mission_time or None,
                                         expected_survivors=self.settings.expected_survivors or None,
                                         park_xy=self.settings.park_xy)

    # ── 실행 ──
    def run(self, seconds: float | None = None) -> None:
        t_start = time.perf_counter()
        t_report, n_report, ms_report = t_start, 0, 0.0
        mission_end = False
        with self.source:
            log.info("파이프라인 시작: %s (Ctrl+C로 종료)", self.source.name)
            try:
                if self.autonomy:
                    self.autonomy.start()      # try 안: 시작 중 Ctrl+C여도 finally의 stop()을 탐
                while self.source.is_open:
                    if seconds and time.perf_counter() - t_start > seconds:
                        break
                    home_at = self.autonomy.home_at if self.autonomy else None
                    if home_at is not None and self.settings.exit_on_home > 0 and time.monotonic() - home_at >= self.settings.exit_on_home:
                        log.info("임무 끝 (출발점 도착 %.0f초 뒤): 파이프라인 종료, 로봇은 %s에 정지", self.settings.exit_on_home,
                                 f"주차 위치 ({self.settings.park_xy})" if self.settings.rth and self.settings.park_xy else "출발점")
                        mission_end = True
                        break
                    if self.is_unity:
                        for ev in self.source.poll_events():
                            self.handle_event(ev)

                    frame = self.source.read(timeout=0.5)
                    if frame is None:
                        continue
                    dets = self.process(frame)

                    n_report += 1
                    ms_report += self.detector.last_inference_ms
                    now = time.perf_counter()
                    if now - t_report >= 10:
                        log.info("처리 %.1f fps, 추론 평균 %.1f ms, 누적 프레임 %d / 사람 탐지 %d / 생존자 %d / 구조대원 제외 %d",
                                 n_report / (now - t_report), ms_report / max(n_report, 1),
                                 self.stats["frames"], self.stats["frames_with_person"], self.stats["survivors"], self.detector.rescuers_ignored)
                        t_report, n_report, ms_report = now, 0, 0.0
            except KeyboardInterrupt:
                log.info("사용자 종료")
            finally:
                if self.autonomy:
                    self.autonomy.stop(release=not mission_end)
        log.info("파이프라인 종료: %s", self.stats)

    def process(self, frame: np.ndarray) -> list[Detection]:
        dets = self.detector.detect(frame)
        self.stats["frames"] += 1
        h, w = frame.shape[:2]

        if dets:
            self.stats["frames_with_person"] += 1
            fid = self.source.last_frame_id if self.is_unity else self.stats["frames"]
            self._recent.append((fid, frame, dets))

        if self.is_unity:
            if self.autonomy and dets:
                self.autonomy.on_detections(self.source.last_frame_id, [(d.x1, d.y1, d.x2, d.y2, d.conf) for d in dets])
            self.source.send_json({
                "type": "detections",
                "id": self.source.last_frame_id,
                "w": w, "h": h,
                "dets": [{"x1": d.x1, "y1": d.y1, "x2": d.x2, "y2": d.y2, "conf": round(d.conf, 3)} for d in dets],
            })
        elif dets and self.settings.save_captures and time.time() - self._last_capture > self.settings.capture_cooldown_sec:
            # Unity가 아닌 입력: 위치 정보가 없으므로 탐지 스냅샷만 저장
            self._last_capture = time.time()
            name = f"detect_{datetime.now():%Y%m%d_%H%M%S}.jpg"
            cv2.imwrite(str(CAPTURES_DIR / name), draw_detections(frame, dets))
            log.info("사람 탐지 %d명 → %s", len(dets), name)
        return dets

    # ── Unity 이벤트 ──
    def handle_event(self, ev: dict) -> None:
        if ev.get("type") != "survivor_confirmed":
            log.debug("이벤트 무시: %s", ev)
            return

        alert = SurvivorAlert(
            survivor_id=int(ev["survivor_id"]),
            lat=float(ev["lat"]), lon=float(ev["lon"]), conf=float(ev.get("conf", 0)),
            x=float(ev.get("x", 0)), z=float(ev.get("z", 0)), hits=int(ev.get("hits", 0)),
            gt_dist=float(ev.get("gt_dist", -1)),
            time=datetime.now().isoformat(timespec="seconds"),
        )
        alert.snapshot = self.save_snapshot(alert)
        self.notifier.send(alert)
        self.stats["survivors"] += 1
        self.source.send_json({"type": "alert_ack", "survivor_id": alert.survivor_id, "snapshot": alert.snapshot})

    def save_snapshot(self, alert: SurvivorAlert) -> str:
        if not self._recent:
            return ""
        # 가장 최근 탐지 프레임에서 신뢰도가 가장 높은 박스를 강조
        _, frame, dets = self._recent[-1]
        img = draw_detections(frame, dets)
        best = max(dets, key=lambda d: d.conf)
        cv2.rectangle(img, (best.x1 - 4, best.y1 - 4), (best.x2 + 4, best.y2 + 4), (0, 0, 255), 3)

        bar_h = 64
        out = np.vstack([np.full((bar_h, img.shape[1], 3), (20, 20, 160), np.uint8), img])
        cv2.putText(out, f"SURVIVOR #{alert.survivor_id}  FOUND", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(out, f"LOCATION {alert.lat:.6f}, {alert.lon:.6f}   CONF {alert.conf:.2f}   {alert.time}",
                    (12, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)

        name = f"survivor_{alert.survivor_id:03d}_{datetime.now():%Y%m%d_%H%M%S}.jpg"
        cv2.imwrite(str(CAPTURES_DIR / name), out)
        return name


if __name__ == "__main__":
    import argparse

    from src.config import setup_logging

    settings = Settings.from_env()
    ap = argparse.ArgumentParser(description="SAR 탐지 파이프라인")
    ap.add_argument("--source", default=settings.source)
    ap.add_argument("--conf", type=float, default=settings.conf)
    ap.add_argument("--seconds", type=float, default=None, help="이 시간 후 종료 (기본: 계속)")
    args = ap.parse_args()

    settings.source = args.source
    settings.conf = args.conf
    setup_logging(settings.log_level)
    Pipeline(settings).run(seconds=args.seconds)
