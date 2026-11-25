# SAR Vision 개발 계획

YOLO(ultralytics) 기반 수색·구조(SAR) 인명 탐지 시스템 + PySide6 GUI.

## 환경

- OS: Windows PC + WSL2 (Ubuntu 24.04)
  - Python: WSL에서 실행
  - Unity 에디터: Windows에서 실행
- GPU: NVIDIA RTX 3050
- Python 3.12 (`.venv`)
- 주요 패키지: ultralytics, torch (CUDA), opencv-python, PySide6, pandas, polars

## 저장소 (GitHub, 비공개)

- Python: https://github.com/clairekim00/sar_vision (`~/sar_vision`)
- Unity: https://github.com/clairekim00/SARVisionSim (`C:\sar_vision unity\SARVisionSim`)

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
- [x] **4. `src/pipeline.py`**: Unity 프레임 → YOLO → 탐지 박스를 Unity로 전송 → 생존자 확정 이벤트 처리 (2026-11-25)
  - 구조대 알림(`RescueNotifier`): `logs/rescue_alerts.jsonl`, `logs/survivors.csv`, 스냅샷 `captures/survivor_*.jpg`
  - 기본 탐지 설정: yolo11n, imgsz 960, conf 0.15, 어두우면 CLAHE 보정
- [ ] **5. `src/gui.py`**: PySide6 GUI (실시간 영상, 탐지 목록, 시작·정지)
- [ ] **6. `src/train.py`**: `data/`로 YOLO 파인튜닝
- [ ] **7. `main.py`**: 실행 진입점

## Unity 시뮬레이션 맵

수색 현장을 Unity로 만들어 드론 시점 영상으로 탐지를 테스트하고, 자동 라벨링으로 합성 학습 데이터를 만든다. (2026-11-24 결정: MuJoCo 대신 Unity. 비전이 핵심이라 실제 같은 렌더링이 중요하기 때문)

- [x] **U1. Unity 프로젝트 생성**: Unity 6 (6000.6.5f1) + URP, Input System 사용 (2026-11-24)
  - 위치: `C:\sar_vision unity\SARVisionSim` (WSL에서는 `/mnt/c/sar_vision unity/SARVisionSim`)
  - 스크립트: `FrameStreamer.cs`(화면 전송), `RobotController.cs`(로봇 주행·헤드 스캔), `RobotEyes.cs`(눈 애니메이션),
    `FollowCamera.cs`(추적 시점), `FireFlicker.cs`, `Editor/SarCityBuilder.cs`(메뉴 SAR > Build Disaster City),
    `Editor/SarHumanBuilder.cs`(조난자), `Editor/SarRobotBuilder.cs`(로봇), `Editor/SarVictimViews.cs`(검증 이미지),
    `Editor/SarBridge.cs`(WSL에서 에디터 조작)
  - 생성물(`Assets/SARGenerated`, `SARCity.unity`)은 git 제외 → 메뉴로 다시 생성
  - SarBridge: 프로젝트의 `SARBridge/cmd.txt`에 `menu SAR/Build World`, `play`, `stop`, `refresh` 등을 쓰면 실행,
    결과는 `SARBridge/console.log`, `bridge.log`, `state.txt`
  - 같은 폴더의 `My project`는 실수로 생긴 빈 프로젝트로 보임 (사용 안 함)
  - 2026-11-24 결정: Ubuntu 듀얼부팅 대신 Windows Unity + WSL Python
- [x] **U2. 맵 제작** (코드 생성, 2026-11-24): 재난 도시 (참고 이미지: 붕괴 도시 + 궤도형 구조 로봇)
  - 3x3 블록 붕괴 건물·잔해 더미, 불탄 차, 화재·연기, 먼지 낀 하늘
  - 조난자 26명: 잔해에 깔림 / 벽에 기대 앉음 / 쓰러짐 / 웅크림 / 서 있음 / 손 흔듦
  - 숲·드론 버전은 이 버전으로 대체
- [x] **U3. 로봇**: 궤도형 차체 + 적십자, 눈 달린 팬·틸트 헤드(눈동자 이동·깜빡임, `SetDetected`로 빨간 눈),
  탐조등, 도로 자동 순찰 + 헤드 좌우 스캔, 수동 조작(P/WASD/C/F/V)
  - 검증 결과 (YOLO11n 기본 모델, conf 0.25, 조난자 시점 이미지 52장):
    서 있음·앉음은 6 m에서 대부분 탐지(0.6~0.85), **쓰러짐·웅크림은 거의 탐지 못 함**
    → U5 합성 데이터 + U6 파인튜닝이 필요한 근거
- [x] **U4. 프레임 스트리밍** (2026-11-24, 1280x720 약 19 fps): Unity 카메라 → TCP(JPEG) → `video_source.py`의 `UnitySource`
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

### 2026-11-25 진행 내용 (Unity)

- 생존자 발견 → 구조대 위치 전송 → 구급차 출동·도착 (구조대원 하차), 미니맵·RESCUE TARGET 패널
- 로봇 탐색: 장애물 지도(NavGrid) + 건물 둘레·건물 안·도로 탐색 지점을 가까운 순으로 방문, 헤드 360°/건물 쪽 훑기
- 'person' 박스가 보이면 3~4 m까지 다가가 멈춰서 확인, 깊이 센서 방식 위치 추정, 구조대원 제외
- 충돌 검사(벽 통과 방지), 출입구로만 건물 진입, 궤도 자국, 잔해 위 차체 기울기, 구급차 회피
- 실사화: Poly Haven PBR 텍스처·HDRI(`tools/fetch_unity_assets.py`), 후처리, 로봇 재디자인, 탐조등·투광등
- **남은 핵심 문제: 누워 있는·깔린 사람 탐지 (기본 YOLO 1/19)** → U5(합성 데이터) + U6(파인튜닝) 필요

### 2026-11-25 오후 수정 (Unity)

- 확정된 생존자 근처(5 m) 탐지는 위치·신뢰도만 갱신하고 다시 확인하러 가지 않음 (`SurvivorTracker.ConfirmedNear`)
  - 이전: 생존자 #1 확정 후 같은 자리를 4초 간격으로 6~7번 재확인 → 탐색이 진행되지 않음
- 구급차가 출동하지 않던 문제: `RescueDispatcher`·`RescueVehicle`이 `RescueTeam.cs` 안에 있어서 씬에 저장되지 않았음
  (MonoBehaviour는 파일 이름 = 클래스 이름이어야 함) → `RescueDispatcher.cs`, `RescueVehicle.cs`로 분리, 맵 다시 생성
  - 확정 후 약 20~40초 안에 도착 확인
- 구조대원 오탐: 구조대원에 충돌체가 없어 깊이 광선이 통과 → 위치가 5 m 밀려 제외 범위를 벗어남 → 충돌체 추가
- 남은 문제: 잔해 위에 누운 조난자를 탐지했는데 위치가 16 m 어긋남 (박스 안 광선이 조난자에 맞지 않음) → 위치 추정 개선 필요
- 구조대원 이송 장면 (`RescueCrew.cs`): 구급차 도착 → 2명이 들것 들고 하차 → 조난자에게 걸어감(NavGrid 경로)
  → 응급 처치 → 서 있음·손 흔듦·앉음은 일으켜 세워 부축, 누움·웅크림은 들것 → 구급차 탑승 → 기지 복귀
  - 신고 위치 3.5 m 안에 사람이 없으면 둘러보고 빈 들것으로 복귀 (오탐 확인)
  - Tab(또는 메뉴 SAR > Camera: Next Target)으로 구조대 시점: 걷는 동안 대열을 따라감, 실내에서는 카메라가 벽 앞으로 당겨짐
- 맵 축소: `SarCityBuilder.Blocks` 상수로 블록 수 지정, 3x3 → 2x2 (조난자 39 → 19명)
- Python: 상·하의 모두 주황(구조복)인 박스는 탐지에서 제외 (`ignore_rescuers`, 기준 0.20; 구조대원 0.28~0.36, 조난자 ~0)
- 열화상 실험 (`SAR > Capture Victim Views (RGB + Thermal)`, `python -m tools.compare_thermal`), 조난자 19명 x 6/12 m = 38쌍:
  - 기본 yolo11n: RGB 45% (17/38) → 열화상 34% (13/38). RGB로 학습한 모델이라 흰 실루엣을 잘 못 잡음
  - 열화상 + 단순 온도 기준(밝기 > 200, 40 px↑): 95% (36/38), 놓친 2개는 실내에서 벽에 가려짐
  - 단, 가상 열화상은 사람만 뜨겁고 불·차·햇빛 받은 벽이 없는 이상적 조건 → 실제보다 낙관적
- **다음에 볼 것 (2026-11-25 중단)**: 2x2 맵에서 로봇이 사람을 보고도 지나침 (사용자 확인, 원인 미조사)
  - 열화상을 실시간 센서로 붙일지 (RGB YOLO + 열화상 온도 기준 결합) 결정 필요
  - 발·손 등 일부만 보이는 사람 탐지 → U5 합성 데이터에 '보이는 부분만' 라벨 + U6 파인튜닝으로 해결 예정

### 다음에 할 일 (2026-11-25 중단 지점)

U5 + U6 (누운·깔린 사람 탐지 개선)을 시작하기로 함. 아직 코드 변경 없음.

1. Unity `Editor/SarDatasetGenerator.cs` (메뉴 SAR > Generate Training Data)
   - `SarCityBuilder`의 `const int Seed`를 바꿀 수 있게 해서 시드 7개로 도시 생성 (6개 학습, 1개 검증)
   - 시드마다 로봇 눈높이(1.2~1.6 m, 가끔 2~4 m) 카메라로 300~350장, 1280x720, FOV 70
   - 조명 무작위: 해 각도·밝기, 안개, 카메라 탐조등 켜짐/꺼짐. 사람 없는 장면 약 15%
   - 라벨: 사람 부위 메시 점을 레이캐스트로 가림 검사 → 보이는 점만으로 박스 (보이는 비율 10%↑, 높이 10 px↑)
   - 그 전에: 깔린 사람 위 판(`VictimDebris/Slab`)과 건물 위층 벽(`Lintel` 등)에 충돌체 추가 (가림 판정용)
   - 출력: `SARBridge/dataset/{images,labels}/{train,val}`
2. Python `src/train.py`: 데이터를 `data/sim/`으로 가져와 `sim.yaml` 생성 → yolo11n 파인튜닝
   (imgsz 960, epochs 30 정도, batch 자동) → `models/sar_person.pt`
3. 비교: 기존 yolo11n vs 파인튜닝 모델 (검증 시드의 조난자 시점 이미지: 서 있음/누움/실내 탐지율)
4. 선택: Mixamo 실사 사람 모델 (사용자가 받아야 함)

## 메모

- 단계마다 단독으로 실행해서 확인할 수 있게 만든다 (`python -m src.detector` 등).
- 결정 사항이나 변경 내용은 이 파일에 계속 적는다.
