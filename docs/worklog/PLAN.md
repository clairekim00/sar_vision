# SAR Vision 개발 계획 (보관)

> 2026년 11월 말 – 12-11의 옛 계획. 12-28에 `docs/PLAN.md`에서 옮김. 저장소 비공개 등 지금과 다른 내용이 있다. 지금 구조는 [ARCHITECTURE.md](../ARCHITECTURE.md), 결론은 [FINDINGS.md](../FINDINGS.md).

YOLO(ultralytics) 기반 수색·구조(SAR) 인명 탐지 시스템. 화면은 Unity가 담당 (GUI 없음, 2026-11-26 결정).

## 환경

- OS: Windows PC + WSL2 (Ubuntu 24.04)
  - Python: WSL에서 실행
  - Unity 에디터: Windows에서 실행
- GPU: NVIDIA RTX 3050
- Python 3.12 (`.venv`)
- 주요 패키지: ultralytics, torch (CUDA), opencv-python, pandas, polars

## 저장소 (GitHub, 비공개)

- Python: https://github.com/clairekim00/sar_vision (`~/sar_vision`)
- Unity: 이 저장소의 `sim/` (Windows 체크아웃 `C:\sar_vision\sim`). 2026-12-03까지는 별도 저장소 SARVisionSim (`C:\sar_vision unity\SARVisionSim`). 2026-12-06 `unity_sim/` → `sim/`으로 이름 변경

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
- ~~5. `src/gui.py`: PySide6 GUI~~ → **삭제** (2026-11-26)
  - 영상·탐지 박스·미니맵·구조 패널은 Unity가 이미 보여 주고, 기록은 logs/·captures/에 남음 → 같은 화면을 두 번 만드는 셈
  - 실제 로봇으로 넘어가 관제 화면이 필요해지면 그때 웹 대시보드로 (WSL에서 띄우고 Windows 브라우저로 보기)
- [x] **6. 학습**: `src/dataset.py`(가져오기·검사·미리보기), `src/train.py`(파인튜닝), `src/evaluate.py`(비교) (2026-11-26)
  - `data/sim/` ← `SARBridge/dataset/`, `sim.yaml` 자동 생성, 라벨 형식 검사
  - yolo11n에서 사람 1클래스 파인튜닝 (30 epoch, imgsz 960, batch 8 = GPU 약 3 GB) → `models/sar_person.pt` (+ `.json` 학습 정보)
  - 평가 3종: 합성 검증 도시(AP50·자세별 재현율) / 조난자 시점 이미지 / 실사 COCO 128장(성능 유지 확인)
  - COCO 128장으로 만든 가짜 데이터로 가져오기 → 학습 → 평가 흐름 확인 완료 (실제 합성 데이터로는 아직)
- [x] **7. `main.py`**: `run`(기본) / `data` / `train` / `eval` (2026-11-26)

## Unity 시뮬레이션 맵

수색 현장을 Unity로 만들어 드론 시점 영상으로 탐지를 테스트하고, 자동 라벨링으로 합성 학습 데이터를 만든다. (2026-11-24 결정: MuJoCo 대신 Unity. 비전이 핵심이라 실제 같은 렌더링이 중요하기 때문)

- [x] **U1. Unity 프로젝트 생성**: Unity 6 (6000.6.5f1) + URP, Input System 사용 (2026-11-24)
  - 위치: `C:\sar_vision\sim` (WSL에서는 `/mnt/c/sar_vision/sim`). 예전 위치 `C:\sar_vision unity\SARVisionSim`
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
    서 있음·앉음은 6 m에서 대부분 탐지(0.6–0.85), **쓰러짐·웅크림은 거의 탐지 못 함**
    → U5 합성 데이터 + U6 파인튜닝이 필요한 근거
- [x] **U4. 프레임 스트리밍** (2026-11-24, 1280x720 약 19 fps): Unity 카메라 → TCP(JPEG) → `video_source.py`의 `UnitySource`
  - Python(WSL)이 서버로 포트를 열고, Unity(Windows)가 `localhost:포트`로 접속
    (WSL2 기본 설정에서 Windows의 localhost가 WSL로 전달되므로 IP 설정·방화벽 작업 불필요)
- [~] **U5. 합성 데이터 생성**: `Editor/SarDatasetGenerator.cs` (메뉴 SAR > Generate Training Data) (2026-11-26 코드 완성, 실행 전)
  - `SarCityBuilder.Build(seed, victimDensity)`: 시드·조난자 밀도 지정 가능 (기본 메뉴는 시드 2024, 밀도 1 → 기존과 같은 도시)
  - 학습 시드 101–106, 검증 시드 201, 시드당 330장, 조난자 밀도 1.6배
  - 라벨: 계획했던 레이캐스트 대신 **사람별 색 마스크 렌더링** (가려짐 포함 / 사람만 두 번) → 보이는 픽셀로 박스
    - 충돌체 없는 벽(Lintel)·바닥판(Slab)·깔림 판에 가려져도 정확 → 충돌체 추가 작업은 필요 없어짐
    - 보이는 비율 10%↑ 또는 400 px↑, 높이 10 px↑. 기준 미달인데 150 px↑ 보이면 장면을 버림
  - 깔린 조난자 이름에 `_Buried` 추가 (자세별 평가용)
  - 에디터를 멈추지 않도록 업데이트마다 6장씩 생성, 진행 창에서 취소 가능, 끝나면 기본 도시 복원
  - Unity 꺼진 상태에서 Unity 내장 Roslyn으로 전체 스크립트 컴파일 확인 (오류 없음)
  - 퀵 테스트(32장)에서 찾아 고친 문제 (2026-11-26):
    - URP **GPU Resident Drawer**가 같은 프레임에서 바꾼 재질·켜짐을 반영하지 않아 가려짐이 무시되고 잔해가 사람으로 읽힘
      → 생성하는 동안만 끄고 끝나면 복원 (PC_RPAsset 설정은 그대로 1)
    - **SSAO**(PC_Renderer)가 Unlit 색도 어둡게 함 → 사람 번호를 R 값 대신 R/G 비율로 읽음
    - 마스크 검사 추가: 검정·사람 색이 아닌 픽셀이 0.2%를 넘으면 중단하고 `mask_error.png` 저장 (틀린 라벨을 조용히 만들지 않음)
  - 수정 후 퀵 테스트: 라벨 박스가 보이는 부분에 정확히 맞음 (깔림·실내·탐조등 장면 확인), 박스 높이 중앙값 29 px
- [~] **U6. 학습·평가** (2026-11-26 1차): 합성 2,310장(학습 1,980 / 검증 330, 박스 3,655) → 30 epoch, 22분 → `models/sar_person.pt`
  - 합성 검증 도시: AP50 0.211 → **0.685**, 재현율 12% → 60% (누움 2%→75%, 엎드림 0%→58%, 웅크림 6%→72%, 깔림 0/10→8/10)
  - 조난자 시점(기본 도시 38장): 39% → **92%** (LyingBack 2/8 → 8/8)
  - **실사 COCO 128장: AP50 0.788 → 0.005 (붕괴)** → 기본 도형 사람만 '사람'으로 배움. 실제 카메라에는 쓸 수 없음
  - 빈 장면 오탐도 0% → 12%
  - **기본 모델은 yolo11n.pt 유지**. 다음: 실사 사람 데이터(COCO)를 섞어 다시 학습해서 실사 성능을 지키면서 누운 사람 탐지를 올리기
  - 이 모델은 `models/sar_person_simonly.pt`로 보관 (비교용)
- [x] **U6 2차: 합성 + 실사 섞어 학습** (2026-11-26 22:40 시작 → 22:48 epoch 5에서 중단 → 2026-11-27 14:35 완료, 평가는 아래 2026-11-27 진행 내용)
  - COCO val2017(5,000장) → 사람 라벨만: `data/coco_person/` 학습 2,943장(사람 없는 사진 550 포함) / 검증 350장
    (`python -m src.dataset --coco`, 처음 한 번 약 860 MB 다운로드 → `data/coco_dl/`)
  - `data/mix.yaml`: 학습 = 합성 1,980 + 실사 2,943 = 4,923장, 검증 = 합성 330 + 실사 350
  - 평가용 COCO 128장(train2017)과 겹치지 않음
  - `main.py train`의 기본이 '실사 섞기'로 바뀜 (`--sim-only`로 합성만)
  - epoch당 약 2분 10초, 30 epoch 약 65분 → `models/sar_person.pt`

### 권장 진행 순서

1 → 2 → 3 → **U1 → U4(최소 장면) → 4 → U2·U3** → **U5** → 6 → **U6** → 7  (5 GUI 삭제)

2026-11-24 변경: Unity를 먼저 연결한다.
- WSL에서는 웹캠을 바로 쓸 수 없고 테스트 영상도 없어서, Python만으로는 4단계를 확인할 입력이 없음
- Python 쪽 Unity 수신(`UnitySource`)은 3단계에서 이미 완성됨
- 그래서 바닥 + 사람 몇 명 + 카메라만 있는 **최소 장면**으로 U4 연결을 먼저 하고,
  탐지 결과를 보면서 맵(U2)과 드론 카메라(U3)를 키운다

### 2026-11-25 진행 내용 (Unity)

- 생존자 발견 → 구조대 위치 전송 → 구급차 출동·도착 (구조대원 하차), 미니맵·RESCUE TARGET 패널
- 로봇 탐색: 장애물 지도(NavGrid) + 건물 둘레·건물 안·도로 탐색 지점을 가까운 순으로 방문, 헤드 360°/건물 쪽 훑기
- 'person' 박스가 보이면 3–4 m까지 다가가 멈춰서 확인, 깊이 센서 방식 위치 추정, 구조대원 제외
- 충돌 검사(벽 통과 방지), 출입구로만 건물 진입, 궤도 자국, 잔해 위 차체 기울기, 구급차 회피
- 실사화: Poly Haven PBR 텍스처·HDRI(`tools/fetch_unity_assets.py`), 후처리, 로봇 재디자인, 탐조등·투광등
- **남은 핵심 문제: 누워 있는·깔린 사람 탐지 (기본 YOLO 1/19)** → U5(합성 데이터) + U6(파인튜닝) 필요

### 2026-11-25 오후 수정 (Unity)

- 확정된 생존자 근처(5 m) 탐지는 위치·신뢰도만 갱신하고 다시 확인하러 가지 않음 (`SurvivorTracker.ConfirmedNear`)
  - 이전: 생존자 #1 확정 후 같은 자리를 4초 간격으로 6–7번 재확인 → 탐색이 진행되지 않음
- 구급차가 출동하지 않던 문제: `RescueDispatcher`·`RescueVehicle`이 `RescueTeam.cs` 안에 있어서 씬에 저장되지 않았음
  (MonoBehaviour는 파일 이름 = 클래스 이름이어야 함) → `RescueDispatcher.cs`, `RescueVehicle.cs`로 분리, 맵 다시 생성
  - 확정 후 약 20–40초 안에 도착 확인
- 구조대원 오탐: 구조대원에 충돌체가 없어 깊이 광선이 통과 → 위치가 5 m 밀려 제외 범위를 벗어남 → 충돌체 추가
- 남은 문제: 잔해 위에 누운 조난자를 탐지했는데 위치가 16 m 어긋남 (박스 안 광선이 조난자에 맞지 않음) → 위치 추정 개선 필요
- 구조대원 이송 장면 (`RescueCrew.cs`): 구급차 도착 → 2명이 들것 들고 하차 → 조난자에게 걸어감(NavGrid 경로)
  → 응급 처치 → 서 있음·손 흔듦·앉음은 일으켜 세워 부축, 누움·웅크림은 들것 → 구급차 탑승 → 기지 복귀
  - 신고 위치 3.5 m 안에 사람이 없으면 둘러보고 빈 들것으로 복귀 (오탐 확인)
  - Tab(또는 메뉴 SAR > Camera: Next Target)으로 구조대 시점: 걷는 동안 대열을 따라감, 실내에서는 카메라가 벽 앞으로 당겨짐
- 맵 축소: `SarCityBuilder.Blocks` 상수로 블록 수 지정, 3x3 → 2x2 (조난자 39 → 19명)
- Python: 상·하의 모두 주황(구조복)인 박스는 탐지에서 제외 (`ignore_rescuers`, 기준 0.20; 구조대원 0.28–0.36, 조난자 ~0)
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
   - 시드마다 로봇 눈높이(1.2–1.6 m, 가끔 2–4 m) 카메라로 300–350장, 1280x720, FOV 70
   - 조명 무작위: 해 각도·밝기, 안개, 카메라 탐조등 켜짐/꺼짐. 사람 없는 장면 약 15%
   - 라벨: 사람 부위 메시 점을 레이캐스트로 가림 검사 → 보이는 점만으로 박스 (보이는 비율 10%↑, 높이 10 px↑)
   - 그 전에: 깔린 사람 위 판(`VictimDebris/Slab`)과 건물 위층 벽(`Lintel` 등)에 충돌체 추가 (가림 판정용)
   - 출력: `SARBridge/dataset/{images,labels}/{train,val}`
2. Python `src/train.py`: 데이터를 `data/sim/`으로 가져와 `sim.yaml` 생성 → yolo11n 파인튜닝
   (imgsz 960, epochs 30 정도, batch 자동) → `models/sar_person.pt`
3. 비교: 기존 yolo11n vs 파인튜닝 모델 (검증 시드의 조난자 시점 이미지: 서 있음/누움/실내 탐지율)
4. 선택: Mixamo 실사 사람 모델 (사용자가 받아야 함)

### 2026-11-27 진행 내용

- 2차 학습(합성 + 실사)이 2026-11-26 22:48에 **epoch 5/30 도중 끊김** (로그에 오류 없음 → PC·WSL이 꺼지면서 중단된 것으로 보임)
  - 그 시점의 `models/sar_person.pt`는 아직 1차(합성만) 모델이었음 (`sar_person_simonly.pt`와 같은 파일)
- `src/train.py`에 `--resume` 추가: `python main.py train --resume`
  - `runs/train/sar_person/weights/last.pt`에서 이어서 학습, 데이터·epoch 등은 `runs/train/sar_person/args.yaml` 값 사용
  - venv에 PyYAML이 없어서 `ultralytics.utils.YAML`로 읽음
  - 4 epoch 가중치 백업: `runs/train/sar_person/weights/last_ep4_backup.pt`
- epoch 5부터 다시 학습 (nohup, 로그 `logs/train_mix_run.log`, GPU 약 3.6 GB)
  - 검증(합성 330 + 실사 350) mAP50: epoch 3 0.353 → 4 0.391 → 5 0.394 (1차의 합성만 검증 0.69와 직접 비교 불가)
  - 끝나면 `models/sar_person.pt`가 새 모델로 바뀌고, 이전 것은 `sar_person.prev.pt`
- 학습 중에는 PC를 끄거나 절전 모드로 두지 않기 (WSL이 멈추면 학습도 끊김)
- 커밋 `2609087` (train `--resume`), `synthetic-finetune` 브랜치 push
- 2차 학습 완료 (14:35, 30 epoch): 검증(합성 + 실사) mAP50 0.670 → `models/sar_person.pt`, 1차는 `sar_person.prev.pt`
- 평가 (`logs/eval_20261127_145131.json`), conf 0.25:

  | | yolo11n | 1차 합성만 | **2차 합성 + 실사** |
  |---|---|---|---|
  | 합성 검증 도시 AP50 | 0.211 | 0.685 | 0.644 |
  | 합성 검증 재현율 | 12% | 60% | 53% |
  | 합성 빈 장면 오탐 | 0% | 12% | 6% |
  | 조난자 시점 (기본 도시 38장) | 39% | 92% | 92% |
  | **실사 COCO 128 AP50** | **0.788** | 0.005 | **0.666** |
  | 실사 재현율 / 정밀도 | 69% / 82% | 2% / 8% | 56% / 79% |

  - 실사 섞기로 붕괴는 막음 (0.005 → 0.666), 조난자 시점 92%는 그대로. 단 **목표(실사 0.75 이상)에는 못 미침**
  - 합성 쪽은 1차보다 조금 낮음: 특히 16 m 이상 먼 사람 38% → 28%, 엎드림 58% → 43%
  - 누움·웅크림은 1차와 거의 같음 (LyingBack 75% → 72%, Curled 72% → 69%)
- **파이프라인 기본 모델은 아직 yolo11n.pt 유지** (실사 성능이 떨어지므로). 다음 실험: backbone 고정(freeze=10) 또는 lr0 낮추기, 실사 비율 늘리기
- Unity: Mixamo 사람 모델로 누운 조난자 (`Editor/SarMixamoHumans.cs`, SARVisionSim `3857ad7`, `synthetic-dataset` 브랜치 push)
  - FBX는 `Assets/People/Mixamo/` (gitignore, 다른 PC에서는 다시 받기): TonicSeizure, StrokeShakingHead, Crawling (모두 X Bot 마네킹)
  - 애니메이션 16개 시점을 정지 메시로 구워(`Assets/SARGenerated/Mixamo`) 뼈 위치로 자세 분류 → LyingBack 32, LyingFront 16 (Crawling은 기는 자세라 엄밀히는 엎드림이 아님), Curled 0
  - 학습 데이터 생성 때 누운 조난자 절반을 Mixamo로 (`mixamo_share` 0.5). 기본 도시는 그대로 (메뉴 SAR > Options > Mixamo People in City, 기본 꺼짐)
  - 따로 둔 난수(`ExtraRng`)를 써서 같은 시드면 도시 배치가 같음 (기본 도시에서 확인)
  - 아직 Mixamo가 섞인 학습 데이터는 만들지 않음

### 2026-11-29 진행 내용: backbone 고정(freeze=10) 실험

- 목적: 2차(합성 + 실사)에서 실사 COCO AP50이 0.788 → 0.666으로 떨어짐 → 실사 특징을 배운 backbone을 그대로 두고
  neck·head만 합성 데이터에 맞추면 실사 성능을 지키면서 누운 사람 탐지를 유지할 수 있는지 확인
  - yolo11: 0–9번 층 = backbone(특징 추출), 10–22번 = neck, 23번 = head(박스 출력) → `freeze=10`이면 backbone 전체 고정
- `src/train.py`에 `--freeze N`, `--name` 추가 (커밋 `eb0717d`, push 완료)
  - `--name`이 `sar_person`이 아니면 결과를 `models/<name>.pt`로 따로 저장 → 2차 모델 `sar_person.pt`는 그대로
  - `--resume`도 `--name`의 실행 폴더를 따름
- 실행 (13:59 시작): `python main.py train --skip-import --freeze 10 --name sar_person_freeze10`
  - 데이터·설정은 2차와 같음 (`data/mix.yaml` 4,923장, 30 epoch, imgsz 960, batch 8)
  - 로그 `logs/train_freeze10.log`, 실행 폴더 `runs/train/sar_person_freeze10/`, 결과 `models/sar_person_freeze10.pt`
  - GPU 약 2.5 GB (2차 3.6 GB), epoch당 약 84초 → 약 42분 예상
  - epoch 1 검증(합성 + 실사) mAP50 0.558 (2차는 epoch 3에 0.353)
  - 판단 기준: 실사 COCO 128 AP50 0.75 이상 + 조난자 시점 탐지율 92% 근처 유지
- 학습 완료 (14:39, 30 epoch, 조기 종료 없음): 검증(합성 + 실사) mAP50 **0.705** (2차 0.670), 최고점은 epoch 29
- 평가 (`logs/eval_20261129_161518.json`), conf 0.25:

  | | yolo11n | 2차 합성 + 실사 | **freeze10** |
  |---|---|---|---|
  | 합성 검증 도시 AP50 | 0.211 | 0.644 | 0.626 |
  | 합성 검증 재현율 / 정밀도 | 12% / 90% | 53% / 86% | 53% / 82% |
  | 합성 빈 장면 오탐 | 0% | 6% | 6% |
  | 조난자 시점 (기본 도시 38장) | 39% | 92% | 92% |
  | **실사 COCO 128 AP50** | **0.788** | 0.666 | **0.730** |
  | 실사 재현율 / 정밀도 | 69% / 82% | 56% / 79% | 64% / 77% |

  - 실사 성능 손실이 절반 이상 줄어듦 (−0.122 → −0.058). 단 **목표 0.75에는 아직 0.02 모자람**
  - 조난자 시점 92%는 그대로 (자세별 결과도 2차와 같음)
  - 합성 쪽 자세별: LyingBack 72% → 64% (하락), LyingFront 43% → 51% (상승), 웅크림·깔림은 같음, 30% 이하만 보이는 사람 10% → 18%
  - 정밀도가 조금 낮아짐 (실사 오탐/장 0.29 → 0.38)
- 판단: 2차보다 확실히 나음 → `sar_person_freeze10.pt`를 현재 가장 좋은 후보로 둠. 파이프라인 기본 모델은 아직 yolo11n.pt (목표 미달)
- 다음 후보: 실사 비율 늘리기 (COCO train2017에서 사람 사진 추가), freeze10 + lr0 낮추기, 오탐 줄이기 위해 사람 없는 사진 늘리기

### 2026-11-29 진행 내용: 실사 비율 늘리기 (freeze10 + COCO train2017 4,500장)

- `src/dataset.py`에 `prepare_coco_extra()`: COCO train2017에서 사진을 골라 한 장씩 받음 (전체 zip 18 GB 대신)
  - 평가용 COCO 128장(`data/coco128`, train2017 일부)은 제외 (겹침 0 확인), 이미 받은 사진은 건너뜀 (끊겨도 이어받기)
  - 결과 `data/coco_person_extra/` (학습 전용, 약 700 MB). `data/mix.yaml` train에 추가, **val은 그대로** → 이전 실험과 점수 비교 가능
  - `python main.py train --skip-import --freeze 10 --coco-extra 4000 --name sar_person_real4k`
    (`--coco-extra N` = 사람 있는 사진 N + 없는 사진 N/8)
- 학습 데이터: 합성 1,980 + 실사 2,943 + 추가 실사 4,500(사람 있음 4,000 / 없음 500) = 9,423장 (실사 60% → 79%)
- 다운로드 16:19–16:25 (6분, 실패 0), 학습 16:25–17:40 (30 epoch, epoch당 약 150초, GPU 2.7 GB)
  - 검증(합성 + 실사) mAP50 **0.724** (freeze10 0.705, 2차 0.670). 매 epoch freeze10보다 0.02–0.04 높았음
- 평가 (`logs/eval_20261129_174218.json`), conf 0.25:

  | | yolo11n | freeze10 | **real4k** |
  |---|---|---|---|
  | 합성 검증 도시 AP50 | 0.211 | 0.626 | 0.628 |
  | 합성 검증 재현율 / 정밀도 | 12% / 90% | 53% / 82% | 52% / 83% |
  | 조난자 시점 (기본 도시 38장) | 39% | 92% | **92%** |
  | **실사 COCO 128 AP50** | 0.788 | 0.730 | **0.756** |
  | 실사 재현율 / 정밀도 | 69% / 82% | 64% / 77% | 66% / 81% |
  | 실사 오탐/장 | 0.30 | 0.38 | 0.30 |

  - **두 기준 모두 통과**: 실사 0.75 이상 (yolo11n 대비 −0.032), 조난자 시점 92% 유지 (자세별도 freeze10과 같음)
  - 실사 오탐이 yolo11n 수준으로 돌아옴 (사람 없는 사진 추가 효과로 보임)
  - 합성 쪽 약해진 곳: 깔림 6/10 → 3/10 (표본 10명이라 흔들림 큼), 앉음 40% → 35%, 엎드림 51% → 46%, 16 m 이상 30% → 27%
  - 좋아진 곳: 서 있음 54% → 61%, LyingBack 64% → 66%
- 판단: **모델 튜닝은 여기서 마무리**. `sar_person_real4k.pt`가 최종 후보
  - 다음: 파이프라인 기본 모델을 `sar_person_real4k.pt`로 바꾸고 Unity 주행으로 확인
    → 그다음 로봇이 사람을 보고도 지나치는 문제, 누운 조난자 위치 16 m 오차
  - 깔린 사람이 약해진 것은 Unity 주행에서 다시 확인 (필요하면 Mixamo + 깔림 장면을 늘린 합성 데이터로 보강)
- **파이프라인 기본 모델 변경**: `yolo11n.pt` → `sar_person_real4k.pt` (`src/config.py`의 `DEFAULT_MODEL`)
  - `models/`는 git 제외 → 다른 PC 등 파일이 없으면 경고 후 `yolo11n.pt`로 실행 (`BASE_MODEL`)
  - `python main.py eval` 기본 비교도 yolo11n vs `sar_person_real4k.pt`
  - 이전 모델로 실행: `SAR_MODEL=yolo11n.pt python main.py`
  - 다음: Unity 주행으로 확인 (아직 안 함)

### 다음에 할 일 (2026-11-26 밤 중단 지점)

- **먼저**: 2차 학습(합성 + 실사)이 끝났는지 확인 → `models/sar_person.json`의 created가 22:40 이후인지,
  `runs/train/sar_person/results.csv`가 30 epoch까지 있는지. 중간에 끊겼으면 `python main.py train --skip-import` 다시 실행
- 비교: `python main.py eval --models yolo11n.pt sar_person_simonly.pt sar_person.pt`
  - 목표: 실사 COCO 128 AP50 0.75 이상 유지 + 합성 검증 도시·조난자 시점에서 누운 사람 탐지 개선
  - 실사가 여전히 많이 떨어지면: 실사 비율 늘리기, lr0 낮추기, backbone 일부 고정(freeze=10)
- 결과가 좋으면 파이프라인 기본 모델을 `sar_person.pt`로 바꾸고 Unity 주행으로 확인

### 이전 계획 (2026-11-26 낮)

1. ~~퀵 테스트~~ (완료, 라벨 정상) — Unity 열고 `SAR > Generate Training Data (Quick Test)` → `python main.py data --src "/mnt/c/sar_vision unity/SARVisionSim/SARBridge/dataset_test" --preview 20`
   → `captures/dataset_preview/`에서 박스가 사람에 딱 맞는지 확인
2. 문제 없으면 `SAR > Generate Training Data` (전체) → `python main.py train` → `python main.py eval`
3. 개선되면 파이프라인 기본 모델을 `sar_person.pt`로 바꾸고 Unity에서 실제 주행으로 확인
4. 남은 문제: 2x2 맵에서 로봇이 사람을 보고도 지나침 (원인 미조사), 누운 조난자 위치 16 m 오차

## 메모

- 단계마다 단독으로 실행해서 확인할 수 있게 만든다 (`python -m src.detector` 등).
- 결정 사항이나 변경 내용은 이 파일에 계속 적는다.
