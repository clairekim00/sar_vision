# SAR Vision

YOLO 기반 수색·구조(SAR) 인명 탐지 시스템입니다.
웹캠, 영상 파일, RTSP 스트림에서 사람을 실시간으로 탐지하고, PySide6 GUI로 결과를 보여 주며, 탐지 이벤트를 스냅샷과 로그로 저장합니다.

> 개발 진행 상황은 [PLAN.md](PLAN.md)에 정리되어 있습니다.

## 설치

Windows + WSL2(Ubuntu 24.04) 기준입니다. Python 코드는 WSL에서 실행합니다.

```bash
bash setup.sh          # 가상환경 생성, 패키지 설치, 동작 확인
source .venv/bin/activate
```

GPU(CUDA)가 있으면 자동으로 사용하고, 없으면 CPU로 동작합니다. WSL에서는 Windows에 설치된 NVIDIA 드라이버를 그대로 쓰므로 WSL 안에 드라이버를 따로 설치하지 않습니다.

### Unity (시뮬레이션 맵용)

Unity Hub와 에디터는 **Windows**에 설치합니다 (unity.com에서 Unity Hub 다운로드 → Unity 6 LTS 설치).
Unity와 Python은 TCP로 통신하며, Unity가 `localhost`로 WSL의 Python에 접속합니다.

Unity 프로젝트 위치: `C:\sar_vision unity\SARVisionSim` (이 저장소 밖, Windows 드라이브)

## 실행

```bash
python main.py
```

> 아직 개발 중입니다. 단계별 실행 방법은 구현이 끝나는 대로 추가합니다.

### 모듈별 테스트

```bash
python -m src.config                              # 현재 설정 출력
python -m src.detector [이미지]                    # 탐지 테스트 → captures/detector_test.jpg
python -m src.video_source data/videos/a.mp4      # 입력 테스트 (--show: 창으로 보기, --seconds N)
python -m src.video_source unity                  # Unity 접속 대기 (포트 5005)
```

### 설정

기본값은 [src/config.py](src/config.py)의 `Settings`에 있고, `SAR_<항목명>` 환경 변수로 바꿀 수 있습니다.

```bash
SAR_CONF=0.5 SAR_SOURCE=data/videos/test.mp4 SAR_DEVICE=cpu python main.py
python -m src.config   # 현재 설정 확인
```

| 변수 | 기본값 | 설명 |
|------|--------|------|
| `SAR_MODEL` | `yolo11n.pt` | `models/` 안의 파일명 또는 경로 |
| `SAR_DEVICE` | `auto` | `auto` / `cpu` / `cuda:0` |
| `SAR_CONF` | `0.15` | 탐지 전송 임계값 (Unity에서 의심 지점·확정 판단) |
| `SAR_IOU` | `0.5` | NMS IoU 임계값 |
| `SAR_IMGSZ` | `960` | 추론 이미지 크기 |
| `SAR_CLASSES` | `0` | 탐지할 클래스 (쉼표 구분, 0 = 사람) |
| `SAR_SOURCE` | `unity` | `unity` / `unity:포트`, 영상 경로, 웹캠 번호, RTSP URL |
| `SAR_CAPTURE_COOLDOWN_SEC` | `3.0` | 스냅샷 저장 최소 간격(초) |
| `SAR_SAVE_CAPTURES` | `true` | 스냅샷 저장 여부 |
| `SAR_LOG_LEVEL` | `INFO` | 로그 레벨 |

## 폴더 구조

```
sar_vision/
├── src/            # 소스 코드
├── models/         # YOLO 가중치 (.pt)
├── data/
│   ├── images/     # 학습 이미지
│   ├── labels/     # YOLO 형식 라벨
│   └── videos/     # 테스트 영상
├── captures/       # 탐지 스냅샷
├── logs/           # 실행 로그, 탐지 이벤트
├── PLAN.md         # 개발 계획
└── requirements.txt
```

## 학습 데이터 형식

`data/images/`와 `data/labels/`에 같은 이름의 파일을 둡니다 (예: `img001.jpg`, `img001.txt`).
라벨은 YOLO 형식으로, 한 줄에 객체 하나씩 적습니다.

```
<class_id> <x_center> <y_center> <width> <height>   # 0~1로 정규화한 값
```
