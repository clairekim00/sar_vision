"""프로젝트 전역 설정과 로깅 설정.

기본값은 Settings 데이터클래스에 있고, 환경 변수(SAR_*)로 덮어쓸 수 있다.
    예) SAR_CONF=0.5 SAR_SOURCE=data/videos/test.mp4 python main.py

단독 실행: python -m src.config
"""

from __future__ import annotations

import logging
import os
from dataclasses import asdict, dataclass, field, fields
from logging.handlers import RotatingFileHandler
from pathlib import Path

# ── 경로 ──────────────────────────────────────────────
ROOT_DIR = Path(__file__).resolve().parent.parent
SRC_DIR = ROOT_DIR / "src"
MODELS_DIR = ROOT_DIR / "models"
DATA_DIR = ROOT_DIR / "data"
IMAGES_DIR = DATA_DIR / "images"
LABELS_DIR = DATA_DIR / "labels"
VIDEOS_DIR = DATA_DIR / "videos"
CAPTURES_DIR = ROOT_DIR / "captures"
LOGS_DIR = ROOT_DIR / "logs"
AUTONOMY_DIR = LOGS_DIR / "autonomy"     # 자율주행: 센서 녹화(*.sarlog)·지도 그림
SIM_DIR = DATA_DIR / "sim"              # Unity 합성 학습 데이터 (SARBridge/dataset 에서 가져옴)
NEG_DIR = DATA_DIR / "sim_neg"          # 잔해를 겨냥한 사람 없는 장면 (SARBridge/dataset_negatives, 오탐 줄이기용)
REAL_DIR = DATA_DIR / "coco128"         # 실사 확인용 COCO 128장 (평가 때 자동 다운로드, train2017 일부)
COCO_PERSON_DIR = DATA_DIR / "coco_person"  # 학습에 섞는 실사 사람 사진 (COCO val2017 → 사람 라벨만)
RUNS_DIR = ROOT_DIR / "runs"            # ultralytics 학습 결과

# Unity 프로젝트 (Windows 드라이브). 다른 위치면 SAR_UNITY_DIR 환경 변수로 지정
UNITY_PROJECT_DIR = Path(os.environ.get("SAR_UNITY_DIR", "/mnt/c/sar_vision/sim"))
UNITY_BRIDGE_DIR = UNITY_PROJECT_DIR / "SARBridge"

FINETUNED_MODEL = "sar_person.pt"       # python main.py train 의 기본 출력 (models/)
BASE_MODEL = "yolo11n.pt"               # COCO 사전학습 모델 (파인튜닝의 시작점, 비교 기준)
# 파이프라인 기본 모델 (2026-11-29): 합성 + 실사 9,423장, backbone 고정 → 실사 AP50 0.756, 조난자 시점 92%
DEFAULT_MODEL = "sar_person_neg.pt"

_RUNTIME_DIRS = (MODELS_DIR, IMAGES_DIR, LABELS_DIR, VIDEOS_DIR, CAPTURES_DIR, LOGS_DIR)

# COCO 클래스 0 = person
PERSON_CLASS_ID = 0


@dataclass
class Settings:
    # 모델
    model: str = DEFAULT_MODEL         # models/ 안의 파일명 또는 경로. 없으면 ultralytics가 자동 다운로드
    device: str = "auto"                # "auto" | "cpu" | "cuda" | "cuda:0" ...
    imgsz: int = 960                   # 960: 멀리 있는 작은 사람 탐지가 640보다 좋음 (비교 2026-11-24)
    conf: float = 0.15                  # 탐지 전송 임계값. Unity: 0.15~ 의심 지점(가까이 가서 확인), 0.35~ 탐지(가까우면 0.25~), 4번 이상이면 확정
    iou: float = 0.50                   # NMS IoU 임계값
    classes: list[int] = field(default_factory=lambda: [PERSON_CLASS_ID])
    low_light_enhance: bool = True      # 어두운 영상은 CLAHE로 대비를 높여서 탐지
    ignore_rescuers: bool = True        # 상·하의 모두 주황 구조복이면 구조대원으로 보고 탐지에서 뺌
    rescuer_orange_ratio: float = 0.20  # 박스 위·아래 절반 각각에서 주황 픽셀이 이 비율 이상이면 구조대원 (구조대원 0.28~0.36, 조난자 ~0)

    # 입력
    source: str = "unity"               # "unity"/"unity:포트", 영상 파일 경로, 웹캠 번호, rtsp:// URL

    # 이벤트 저장
    capture_cooldown_sec: float = 3.0   # 같은 장면을 연속으로 저장하지 않도록 하는 최소 간격
    save_captures: bool = True

    # 자율주행 (src/autonomy): Unity 라이다·주행 기록으로 지도 만들기
    autonomy: bool = True               # Unity 입력일 때 센서 패킷을 받아 지도 생성·녹화
    map_cell: float = 0.5               # 지도 칸 크기 (m)
    record_sensors: bool = True         # logs/autonomy/*.sarlog 로 센서 녹화 (python main.py map --replay 로 재생)
    drive: bool = False                 # True: Python 경계 탐색이 로봇을 운전 (cmd_vel). False: 지도만 만들고 로봇은 Unity 자체 탐색
    local_planner: str = "dwa"          # 지역 회피: "dwa" (움직이는 물체 예측) / "pp" (pure pursuit + 정지, 2단계 비교 기준)
    ekf: bool = False                   # EKF(엔코더 전진 + IMU 자이로)를 스캔 정합 예측으로 (Unity 패킷에 IMU가 있어야 동작, 2026-12-07~)
    gyro_tail: bool = False             # EKF 예측에서 스캔 직전 빠진 자이로 조각(0~50 ms)을 마지막 값으로 채우기 (ekf일 때, 녹화 비교는 worklog 12-24)
    start_still: bool = False           # 로봇이 도는 중(10°/s 초과)이면 멈춰 세운 뒤 지도를 시작 (Unity 패킷에 IMU가 있을 때, 녹화 비교는 worklog 12-28)
    dyn_cell: float = 0.0               # 움직이는 점을 스캔 정합에서 빼기: 빈 칸 격자 크기 m (0 = 끔, 켤 때 0.25). 녹화·sim2d 비교는 worklog 12-24
    move_win: float = 0.0               # 움직이는 물체의 점만 스캔 정합에서 빼기: 몇 초 전 스캔과 비교할지 (0 = 끔, 켤 때 1.5와 dyn_cell 0). 녹화 비교는 worklog 12-28
    field_every: int = 10               # 스캔 정합 점수판(likelihood field)을 스캔 몇 번마다 다시 만들지 (1 = 매 스캔). 녹화 비교는 worklog 12-28
    survivor_check: str = "off"         # 생존자 의심 탐지 확인: "off" / "check" (다가가 바라봄) / "verify" (+ 바라보는 동안 잡힌 비율로 판정)
    triangulate: bool = False           # 바닥에 투영 못 하는 박스(하체가 가린 사람)를 여러 자리에서 본 방향의 교차로 찾아 확인 (survivor_check="verify"일 때, worklog 12-28)
    collision_guard: bool = False       # 충돌 예측: 움직이는 물체와 3초 안에 부딪힐 명령(후진·회전·정지 포함)을 바꿈 (drive·dwa일 때, 2026-12-30~)
    late_check: bool = False            # 나중에 들르기: 임무 시간 60%가 지나거나 탐색이 끝나면 약하게 본 자리도 확인하러 감 (rth·mission_time·survivor_check일 때, 2027-01-01~). Unity 9회에서 기준 미달이라 꺼 둠 (worklog 2027-01-01)
    rth: bool = False                   # 출발점 복귀: 생존자 모두 확정 / 시간 한도 / 탐색 끝이면 출발점으로 돌아와 정지 (drive일 때, 2026-12-07~)
    mission_time: float = 0.0           # 임무 시간 한도 (초, 0 = 없음). 남은 시간이 복귀 예상 시간보다 작아지면 복귀
    expected_survivors: int = 0         # 신고된 요구조자 수 (0 = 모름). 확정 수가 이만큼이면 복귀
    park_xy: str = "-38,-38"            # 임무 끝 주차 위치 "x,y" (지도 = Unity 좌표, 임무 정보: 지휘소가 정한 대기 장소). 출발점(교차로)에 서 있으면 구급차를 막음. "" = 출발점에 정지 (2026-12-08~)
    exit_on_home: float = 5.0           # 출발점 도착(임무 끝) 뒤 이 초만큼 더 녹화하고 프로그램 종료, 로봇은 그 자리에 정지 (0 = 계속 대기, 2026-12-08~)

    # 로깅
    log_level: str = "INFO"

    @property
    def model_path(self) -> Path:
        """절대경로·존재하는 경로는 그대로, 그 외에는 models/ 아래 경로.
        models/에 파일이 없으면 ultralytics가 그 위치로 자동 다운로드한다.
        기본 모델(파인튜닝 결과)은 git에 없으므로, 이 PC에 없으면 BASE_MODEL로 대신한다."""
        p = Path(self.model)
        if p.is_absolute() or p.exists():
            return p
        if self.model == DEFAULT_MODEL and not (MODELS_DIR / p).exists():
            logging.getLogger(__name__).warning(
                "기본 모델 %s 가 models/에 없어 %s 로 실행합니다 (학습: python main.py train ...)", DEFAULT_MODEL, BASE_MODEL)
            return MODELS_DIR / BASE_MODEL
        return MODELS_DIR / p

    @classmethod
    def from_env(cls, prefix: str = "SAR_") -> "Settings":
        """SAR_<필드명 대문자> 환경 변수로 기본값을 덮어쓴다."""
        s = cls()
        for f in fields(cls):
            raw = os.environ.get(f"{prefix}{f.name.upper()}")
            if raw is None:
                continue
            setattr(s, f.name, _parse(raw, getattr(s, f.name)))
        return s


def _parse(raw: str, current):
    """현재 값의 타입에 맞춰 문자열을 변환한다."""
    if isinstance(current, bool):
        return raw.strip().lower() in ("1", "true", "yes", "on")
    if isinstance(current, int):
        return int(raw)
    if isinstance(current, float):
        return float(raw)
    if isinstance(current, list):
        return [int(x) for x in raw.split(",") if x.strip()]
    return raw


def resolve_device(device: str = "auto") -> str:
    """'auto'면 CUDA 사용 가능 여부를 보고 'cuda:0' 또는 'cpu'를 고른다."""
    if device != "auto":
        return device
    import torch  # 무거운 import라 필요할 때만

    return "cuda:0" if torch.cuda.is_available() else "cpu"


def ensure_dirs() -> None:
    for d in _RUNTIME_DIRS:
        d.mkdir(parents=True, exist_ok=True)


def setup_logging(level: str = "INFO", log_file: str = "sar_vision.log") -> logging.Logger:
    """콘솔 + logs/ 파일(5MB x 3개 순환)로 로그를 남긴다. 여러 번 호출해도 핸들러가 중복되지 않는다."""
    ensure_dirs()
    logger = logging.getLogger("sar_vision")
    logger.setLevel(level.upper())

    if not logger.handlers:
        fmt = logging.Formatter("%(asctime)s [%(levelname)s] %(name)s: %(message)s", "%Y-%m-%d %H:%M:%S")

        console = logging.StreamHandler()
        console.setFormatter(fmt)
        logger.addHandler(console)

        file = RotatingFileHandler(LOGS_DIR / log_file, maxBytes=5 * 1024 * 1024, backupCount=3, encoding="utf-8")
        file.setFormatter(fmt)
        logger.addHandler(file)

    return logger


def get_logger(name: str) -> logging.Logger:
    """모듈별 로거. 예) log = get_logger(__name__)"""
    return logging.getLogger(f"sar_vision.{name.split('.')[-1]}")


if __name__ == "__main__":
    settings = Settings.from_env()
    log = setup_logging(settings.log_level)
    log.info("ROOT_DIR = %s", ROOT_DIR)
    for k, v in asdict(settings).items():
        log.info("%-22s = %r", k, v)
    log.info("%-22s = %r", "model_path", settings.model_path)
    log.info("%-22s = %s", "resolved device", resolve_device(settings.device))
