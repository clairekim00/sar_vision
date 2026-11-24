# SAR Vision 개발 계획

YOLO(ultralytics) 기반 수색·구조(SAR) 인명 탐지 시스템 + PySide6 GUI.

## 환경

- OS: Windows PC + WSL2 (Ubuntu 24.04)
  - Python: WSL에서 실행
  - Unity 에디터: Windows에서 실행
- GPU: NVIDIA RTX 3050
- Python 3.12 (`.venv`)
- 주요 패키지: ultralytics, torch (CUDA), opencv-python, PySide6, pandas, polars

## 폴더 구조

| 경로 | 용도 |
|------|------|
| `src/` | 소스 코드 |
| `models/` | YOLO 가중치 (`.pt`) |
| `data/images`, `data/labels` | 학습용 이미지 / YOLO 라벨 |
| `data/videos` | 테스트용 영상 |
| `captures/` | 탐지 시 저장되는 스냅샷 |
| `logs/` | 실행 로그, 탐지 이벤트 기록 |

## 진행 단계

상태: `[ ]` 할 일 · `[~]` 진행 중 · `[x]` 완료


- [x] **1. `src/config.py`**: 경로, 모델, 임계값 등의 설정과 로깅 설정 (2026-11-24)
  - 기본 모델 `yolo11n.pt`, conf 0.40, 사람 클래스(0)만 탐지
  - 환경 변수 `SAR_*`로 덮어쓰기 가능, 로그는 `logs/sar_vision.log`
- [x] **2. `src/detector.py`**: YOLO 래퍼 (프레임 → 탐지 결과, GPU 자동 선택) (2026-11-24)
  - `Detector.detect(frame) -> list[Detection]`, `draw_detections()`로 박스 표시
  - 모델은 `models/`에 자동 다운로드, bus.jpg 기준 GPU 추론 약 31 ms
- [x] **3. `src/video_source.py`**: 웹캠 / 영상 파일 / RTSP / Unity 입력 통합 (2026-11-24)
  - `open_source(source)` → `VideoSource` (`for frame in src:`로 사용)
  - 실시간 소스는 백그라운드 스레드로 최신 프레임만 유지 (지연 누적 방지), 파일은 원래 FPS로 재생
  - `UnitySource` 수신 쪽 완성: 포트 5005, `[4바이트 길이][JPEG]` 프로토콜, 재접속 지원
    → U4에서는 Unity C# 송신 스크립트만 만들면 됨
  - 기본 입력은 `unity` (웹캠 불필요. 웹캠·RTSP 코드는 나중에 실제 카메라용으로 남겨 둠)
- [ ] **4. `src/pipeline.py`**: 입력 → 탐지 → 박스 표시 → 이벤트 저장 (`captures/`, `logs/`)
- [ ] **5. `src/gui.py`**: PySide6 GUI (실시간 영상, 탐지 목록, 시작·정지)
- [ ] **6. `src/train.py`**: `data/`로 YOLO 파인튜닝
- [ ] **7. `main.py`**: 실행 진입점

## Unity 시뮬레이션 맵

수색 현장을 Unity로 만들어 드론 시점 영상으로 탐지를 테스트하고, 자동 라벨링으로 합성 학습 데이터를 만든다. (2026-11-24 결정: MuJoCo 대신 Unity. 비전이 핵심이라 실제 같은 렌더링이 중요하기 때문)

- [x] **U1. Unity 프로젝트 생성**: Unity 6 (6000.6.5f1) + URP, Input System 사용 (2026-11-24)
  - 위치: `C:\sar_vision unity\SARVisionSim` (WSL에서는 `/mnt/c/sar_vision unity/SARVisionSim`)
  - 스크립트: `Assets/Scripts/FrameStreamer.cs`(화면 전송), `FlyCamera.cs`(드론 조작),
    `Editor/SarSceneSetup.cs`(메뉴 SAR > Setup Test Scene)
  - 같은 폴더의 `My project`는 실수로 생긴 빈 프로젝트로 보임 (사용 안 함)
  - Unity Hub·에디터는 Windows에 설치, 프로젝트 폴더는 `\\wsl$\Ubuntu\home\claire\sar_vision\unity`
    (WSL 경로가 느리면 Windows 드라이브에 두고 경로만 기록)
  - 2026-11-24 결정: Ubuntu 듀얼부팅 대신 Windows Unity + WSL Python
- [ ] **U2. 맵 제작**: 산악·숲 지형, 조난자(서 있음/쓰러짐/일부 가려짐) 배치, 시간대·날씨 변화
- [ ] **U3. 드론 카메라**: 키보드 조작 + 웨이포인트 자동 비행, 고도·화각 조절
- [ ] **U4. 프레임 스트리밍**: Unity 카메라 → TCP(JPEG) → `video_source.py`의 `UnitySource`
  - Python(WSL)이 서버로 포트를 열고, Unity(Windows)가 `localhost:포트`로 접속
    (WSL2 기본 설정에서 Windows의 localhost가 WSL로 전달되므로 IP 설정·방화벽 작업 불필요)
- [ ] **U5. 합성 데이터 생성**: 사람 위치로 YOLO 라벨 자동 생성 → `data/images`, `data/labels`
- [ ] **U6. 학습·평가**: 6단계 `train.py`로 파인튜닝, 기본 모델과 탐지 성능 비교

### 권장 진행 순서

1 → 2 → 3 → **U1 → U4(최소 장면) → 4 → U2·U3** → 5 → **U5** → 6 → **U6** → 7

2026-11-24 변경: Unity를 먼저 연결한다.
- WSL에서는 웹캠을 바로 쓸 수 없고 테스트 영상도 없어서, Python만으로는 4단계를 확인할 입력이 없음
- Python 쪽 Unity 수신(`UnitySource`)은 3단계에서 이미 완성됨
- 그래서 바닥 + 사람 몇 명 + 카메라만 있는 **최소 장면**으로 U4 연결을 먼저 하고,
  탐지 결과를 보면서 맵(U2)과 드론 카메라(U3)를 키운다

## 메모

- 단계마다 단독으로 실행해서 확인할 수 있게 만든다 (`python -m src.detector` 등).
- 결정 사항이나 변경 내용은 이 파일에 계속 적는다.
