"""YOLO 래퍼: BGR 프레임을 넣으면 Detection 리스트를 돌려준다.

단독 실행:
    python -m src.detector                      # ultralytics 샘플 이미지(bus.jpg)로 테스트
    python -m src.detector path/to/image.jpg    # 지정 이미지로 테스트
결과 이미지는 captures/detector_test.jpg 에 저장된다.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import cv2
import numpy as np

from src.config import PERSON_CLASS_ID, Settings, get_logger, resolve_device

log = get_logger(__name__)


@dataclass(frozen=True)
class Detection:
    x1: int
    y1: int
    x2: int
    y2: int
    conf: float
    class_id: int
    class_name: str

    @property
    def bbox(self) -> tuple[int, int, int, int]:
        return self.x1, self.y1, self.x2, self.y2

    @property
    def center(self) -> tuple[int, int]:
        return (self.x1 + self.x2) // 2, (self.y1 + self.y2) // 2

    @property
    def area(self) -> int:
        return max(0, self.x2 - self.x1) * max(0, self.y2 - self.y1)


def enhance_low_light(frame: np.ndarray, dark_threshold: float = 90.0) -> np.ndarray:
    """어두운 영상이면 CLAHE로 밝기 대비를 높인다 (밝으면 그대로).

    밝기(L 채널) 평균이 dark_threshold보다 낮을 때만 적용한다. 그림자 속·실내의 사람이 잘 보이게 하는 용도.
    """
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    if float(l.mean()) >= dark_threshold:
        return frame
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    return cv2.cvtColor(cv2.merge((clahe.apply(l), a, b)), cv2.COLOR_LAB2BGR)


def orange_ratio(frame: np.ndarray, x1: int, y1: int, x2: int, y2: int) -> float:
    """박스 영역에서 주황(구조복) 픽셀 비율. HSV 색상 5~22, 채도·밝기가 충분히 높은 픽셀."""
    h, w = frame.shape[:2]
    x1, x2 = max(0, x1), min(w, x2)
    y1, y2 = max(0, y1), min(h, y2)
    if x2 - x1 < 2 or y2 - y1 < 2:
        return 0.0
    hsv = cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (5, 140, 100), (22, 255, 255))
    return float(np.count_nonzero(mask)) / mask.size


def is_rescuer(frame: np.ndarray, d: "Detection", min_ratio: float = 0.20) -> bool:
    """주황 구조복(상·하의 모두 주황)을 입은 사람인지. 조난자의 주황 상의만으로는 걸러지지 않도록
    박스를 위·아래 절반으로 나눠 둘 다 주황이어야 한다. 누운 사람(가로로 긴 박스)은 좌·우로 나눈다."""
    if d.x2 - d.x1 > d.y2 - d.y1:
        mid = (d.x1 + d.x2) // 2
        a = orange_ratio(frame, d.x1, d.y1, mid, d.y2)
        b = orange_ratio(frame, mid, d.y1, d.x2, d.y2)
    else:
        mid = (d.y1 + d.y2) // 2
        a = orange_ratio(frame, d.x1, d.y1, d.x2, mid)
        b = orange_ratio(frame, d.x1, mid, d.x2, d.y2)
    return a >= min_ratio and b >= min_ratio


class Detector:
    def __init__(self, settings: Settings | None = None):
        from ultralytics import YOLO  # 무거운 import라 생성 시점에

        self.settings = settings or Settings.from_env()
        self.device = resolve_device(self.settings.device)

        model_path = self.settings.model_path
        log.info("모델 로드: %s (device=%s)", model_path, self.device)
        self.model = YOLO(str(model_path))
        self.names: dict[int, str] = self.model.names

        self.last_inference_ms: float = 0.0
        self.rescuers_ignored = 0           # 주황 구조복이라 뺀 박스 수
        self._warmup()

    def _warmup(self) -> None:
        """첫 추론의 CUDA 초기화 지연을 미리 처리한다."""
        dummy = np.zeros((self.settings.imgsz, self.settings.imgsz, 3), dtype=np.uint8)
        self.detect(dummy)
        log.info("워밍업 완료 (%.1f ms)", self.last_inference_ms)

    def detect(self, frame: np.ndarray) -> list[Detection]:
        """BGR 프레임(H, W, 3)에서 객체를 탐지한다."""
        s = self.settings
        t0 = time.perf_counter()
        if s.low_light_enhance:
            frame = enhance_low_light(frame)
        result = self.model.predict(
            frame,
            imgsz=s.imgsz,
            conf=s.conf,
            iou=s.iou,
            classes=s.classes or None,
            device=self.device,
            verbose=False,
        )[0]
        self.last_inference_ms = (time.perf_counter() - t0) * 1000

        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            return []

        xyxy = boxes.xyxy.cpu().numpy().astype(int)
        confs = boxes.conf.cpu().numpy()
        cls_ids = boxes.cls.cpu().numpy().astype(int)
        dets = [
            Detection(int(x1), int(y1), int(x2), int(y2), float(c), int(k), self.names.get(int(k), str(k)))
            for (x1, y1, x2, y2), c, k in zip(xyxy, confs, cls_ids)
        ]
        if s.ignore_rescuers:
            kept = [d for d in dets if d.class_id != PERSON_CLASS_ID or not is_rescuer(frame, d, s.rescuer_orange_ratio)]
            self.rescuers_ignored += len(dets) - len(kept)
            dets = kept
        return dets


def draw_detections(frame: np.ndarray, detections: list[Detection], color=(0, 0, 255)) -> np.ndarray:
    """탐지 박스와 라벨을 그린 사본을 돌려준다 (원본은 건드리지 않음)."""
    out = frame.copy()
    for d in detections:
        cv2.rectangle(out, (d.x1, d.y1), (d.x2, d.y2), color, 2)
        label = f"{d.class_name} {d.conf:.2f}"
        (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        ty = max(d.y1, th + base + 2)
        cv2.rectangle(out, (d.x1, ty - th - base - 2), (d.x1 + tw + 4, ty), color, -1)
        cv2.putText(out, label, (d.x1 + 2, ty - base - 1), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return out


if __name__ == "__main__":
    import sys
    from pathlib import Path

    from src.config import CAPTURES_DIR, setup_logging

    settings = Settings.from_env()
    setup_logging(settings.log_level)

    if len(sys.argv) > 1:
        img_path = Path(sys.argv[1])
    else:
        import ultralytics

        img_path = Path(ultralytics.__file__).parent / "assets" / "bus.jpg"

    frame = cv2.imread(str(img_path))
    if frame is None:
        sys.exit(f"이미지를 읽을 수 없습니다: {img_path}")

    det = Detector(settings)

    # 속도 측정 (10회 평균)
    times = []
    for _ in range(10):
        dets = det.detect(frame)
        times.append(det.last_inference_ms)

    log.info("입력: %s (%dx%d)", img_path, frame.shape[1], frame.shape[0])
    log.info("탐지 %d개, 평균 추론 %.1f ms", len(dets), sum(times) / len(times))
    for d in dets:
        log.info("  %-8s conf=%.2f bbox=%s", d.class_name, d.conf, d.bbox)

    out_path = CAPTURES_DIR / "detector_test.jpg"
    cv2.imwrite(str(out_path), draw_detections(frame, dets))
    log.info("결과 저장: %s", out_path)
