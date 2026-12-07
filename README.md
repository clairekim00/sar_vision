# SAR Vision

재난 현장 시뮬레이션(Unity)에서 탱크형 로봇이 스스로 지도를 만들며 탐색하고,
YOLO로 요구조자를 찾아 구조대에 알리는 수색·구조(SAR) 시스템입니다.

- **인식**: Unity 합성 데이터(누운·깔린 사람 + 잔해 빈 장면)로 파인튜닝한 YOLO11n
- **자율주행 (직접 구현)**: 스캔 정합 SLAM + log-odds 점유 격자, frontier 탐색 + Dijkstra 경로,
  DWA 지역 회피, 움직이는 물체(구조대원·구급차) 추적·양보, 깊이 카메라로 라이다 아래 낮은 잔해 감지
- **평가 설계**: Unity가 주는 정답(위치·장애물 격자)은 지표 계산에만 쓰고, 알고리즘에는 라이다와 노이즈 섞인 주행 기록만 입력
- **구조**: Unity(센서·물리·화면 표시) ↔ Python(인식·자율주행) TCP 한 연결 (별도 GUI 없음)

> 결과 요약(포트폴리오용): [reports/PORTFOLIO_SUMMARY.md](reports/PORTFOLIO_SUMMARY.md)
> 개발 진행 상황은 [docs/PLAN.md](docs/PLAN.md), 시스템 구조·통신 규약은 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)에 정리되어 있습니다.

## System Architecture (현재)

```
[ Unity (Windows) — 재난 현장 · 탱크형 로봇 · 구조대 ]
       │  TCP 한 연결 (포트 5005)
       │
       ├──► 카메라 프레임 (JPEG) ─────────────► [ pipeline.py → detector.py (YOLO) ]
       │◄── detections · alert_ack ◄──────────────────┘
       │      Unity SurvivorTracker가 여러 프레임으로 생존자 확정 → 구조대 출동
       │
       ├──► 라이다 360빔 · 주행 기록 · 깊이 ───► [ autonomy/node.py (별도 스레드) ]
       │                                           slam → grid → tracker → planner → dwa
       │◄── cmd_vel ◄─────────────────────────────────┘
```

탐지와 자율주행은 같은 연결을 쓰지만 서로 기다리지 않습니다 (탐지 GPU 약 17 fps).
모듈별 세부 흐름은 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 3장을 참고하세요.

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

Unity 프로젝트는 이 저장소의 [`sim/`](sim/) 폴더입니다. Python은 WSL에서, Unity는 Windows에서 빨라야 하므로
**같은 저장소를 두 곳에 받아 필요한 부분만 체크아웃**합니다 (sparse checkout).

| 위치 | 체크아웃 | 용도 |
|---|---|---|
| WSL `~/sar_vision` | `sim/` 제외 전부 | Python 실행·학습 |
| Windows `C:\sar_vision` (WSL에서 `/mnt/c/sar_vision`) | `sim/` + 루트 파일 | Unity Hub에서 `C:\sar_vision\sim`를 프로젝트로 열기 |

```bash
# Windows 쪽 체크아웃 만들기 (WSL에서 실행)
git clone --no-checkout https://github.com/clairekim00/sar_vision.git /mnt/c/sar_vision
cd /mnt/c/sar_vision && git sparse-checkout set sim && git checkout main

# WSL 쪽에서 sim/ 빼기
cd ~/sar_vision && git sparse-checkout set --no-cone '/*' '!/sim/'
```

두 체크아웃은 같은 GitHub 저장소로 push합니다. 한쪽에서 push했으면 다른 쪽은 `git pull`.
Unity 위치가 다르면 `SAR_UNITY_DIR` 환경 변수로 지정합니다 (기본 `/mnt/c/sar_vision/sim`).

## 실행

```bash
python main.py                     # 탐지 파이프라인 (Unity 접속 대기, 포트 5005) → Unity에서 Play
python main.py run --source data/videos/a.mp4 --seconds 60
python main.py run --model sar_person.pt          # 파인튜닝 모델로 실행
```

## 파인튜닝 (누운·깔린 사람 탐지 개선)

1. **Unity**: 메뉴 `SAR > Generate Training Data`
   - 시드가 다른 도시 7개(학습 6 + 검증 1)에서 330장씩, 약 2,300장 + YOLO 라벨 → `SARBridge/dataset/`
   - 라벨은 사람마다 다른 색의 마스크를 렌더링해 **보이는 부분만** 박스로 만듦 (가려진 사람도 정확)
   - 먼저 `SAR > Generate Training Data (Quick Test)`(32장)로 확인하면 좋음 → `python main.py data --src ".../SARBridge/dataset_test"`
   - 끝나면 기본 도시(시드 2024)를 다시 만들어 둠. 중간에 멈추려면 진행 창의 Cancel
2. **학습**: `python main.py train` → `data/sim/`으로 가져와 검사 → COCO 실사 사람 사진과 섞어 yolo11n 파인튜닝 (30 epoch, imgsz 960) → `models/sar_person.pt`
   - 합성만으로 학습하면 실제 사진의 사람을 못 잡게 됨 (COCO AP50 0.79 → 0.005). 그래서 실사를 섞는 것이 기본 (`--sim-only`로 끔)
   - COCO val2017은 처음 한 번 약 860 MB 다운로드 (`data/coco_dl/` → `data/coco_person/`)
3. **비교**: `python main.py eval` → yolo11n vs 파이프라인 기본 모델 `sar_person_neg.pt`
   - 합성 검증 도시: AP50, 재현율, 자세·실내·깔림·보이는 비율·거리별 재현율
   - 조난자 시점 이미지 (`SAR > Capture Victim Views`): 자세별 탐지율
   - 실사 사진 COCO 128장: 실제 사람 탐지 성능이 떨어지지 않았는지 확인
   - 결과는 `logs/eval_<시각>.json`

```bash
python main.py data --preview 20   # 라벨 확인 이미지 → captures/dataset_preview/ (초록 = 라벨, 회색 = 기준 미달)
python main.py train --epochs 50 --batch 8 --skip-import
python main.py eval --models yolo11n.pt yolo11s.pt sar_person.pt --conf 0.25
```

### 모듈별 테스트

```bash
python -m src.config                              # 현재 설정 출력
python -m src.detector [이미지]                    # 탐지 테스트 → captures/detector_test.jpg
python -m src.video_source data/videos/a.mp4      # 입력 테스트 (--show: 창으로 보기, --seconds N)
python -m src.video_source unity                  # Unity 접속 대기 (포트 5005)
python -m src.pipeline --seconds 30               # 파이프라인만
python -m src.dataset --check-only                # data/sim 라벨 검사
```

### 설정

기본값은 [src/config.py](src/config.py)의 `Settings`에 있고, `SAR_<항목명>` 환경 변수로 바꿀 수 있습니다.

```bash
SAR_CONF=0.5 SAR_SOURCE=data/videos/test.mp4 SAR_DEVICE=cpu python main.py
python -m src.config   # 현재 설정 확인
```

| 변수 | 기본값 | 설명 |
|------|--------|------|
| `SAR_MODEL` | `sar_person_neg.pt` | `models/` 안의 파일명 또는 경로 (없으면 `yolo11n.pt`로 실행) |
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
├── main.py              # 실행 진입점 (run / map / data / train / eval)
├── src/                 # 소스 코드 (탐지: detector·pipeline, 자율주행: autonomy/)
├── tools/               # 평가 스크립트 (eval_sim2d·eval_slam·eval_locate), 자산 도구
├── sim/                 # Unity 프로젝트 (Windows 체크아웃에서 엶)
├── reports/             # 포트폴리오 요약, 날짜별 보고서·사례, 그림
├── docs/                # 구조(ARCHITECTURE), 확정 결론(FINDINGS), 계획(PLAN), 지난 작업 기록(worklog/)
├── WORKLOG.md           # 오늘 작업 기록 (자율주행)
├── WORKLOG_DETECTION.md # 작업 기록 (탐지·오탐)
├── models/              # YOLO 가중치 (.pt), 파인튜닝 결과 sar_person.pt
├── data/
│   ├── sim/             # Unity 합성 학습 데이터 (main.py train이 가져옴)
│   ├── coco128/         # 실사 확인용 (평가 때 자동 다운로드)
│   ├── images/          # (실제) 학습 이미지
│   ├── labels/          # YOLO 형식 라벨
│   └── videos/          # 테스트 영상
├── runs/                # 학습 결과 그래프·가중치 (ultralytics)
├── captures/            # 탐지 스냅샷
├── logs/                # 실행 로그, 센서 녹화(autonomy/*.sarlog)
└── requirements.txt
```

## 학습 데이터 형식

`data/images/`와 `data/labels/`에 같은 이름의 파일을 둡니다 (예: `img001.jpg`, `img001.txt`).
라벨은 YOLO 형식으로, 한 줄에 객체 하나씩 적습니다.

```
<class_id> <x_center> <y_center> <width> <height>   # 0~1로 정규화한 값
```

## Roadmap: ROS 2 (Jazzy) 전환

기존 TCP 규약은 유지하고, Python 브리지 노드가 `/scan` `/odom` `/imu` `/tf` `/map`을 발행하는 방식으로 전환합니다.
직접 구현한 알고리즘(스캔 정합 SLAM, frontier 탐색, DWA, 깊이 카메라 낮은 잔해 감지)은 그대로 노드로 감쌉니다.

새로 추가할 것:
- 궤도형(스키드 스티어) 슬립 모델 + IMU 시뮬레이션
- EKF (주행 기록 + IMU) → 스캔 정합 예측값으로 사용, `robot_localization`과 비교
- 궤도형 특화 DWA 튜닝
- 임무 FSM: 탐색 → 요구조자 발견 → 출발점 복귀
- RViz2에서 지도·위치·생존자 마커 표시

```
[ Unity 3D (재난 환경 & 탱크형 로봇) ]
       │  (TCP 5005 → unity_bridge_node)
       ├──► /wheel/odom      (nav_msgs/Odometry)      ──┐
       ├──► /imu/data        (sensor_msgs/Imu)        ──┼─► [ 1. ekf_localization_node ]
       │                                                │          │ (/odometry/filtered)
       │                                                │          ▼
       ├──► /scan            (sensor_msgs/LaserScan)  ──┼─► [ 2. custom_slam_node (직접 구현 스캔정합) ]
       │                                                │          │ (/map, TF: map -> odom)
       │                                                │          ▼
       │                                                ├─► [ 3. mission_manager_node (FSM 상태제어) ]
       │                                                │          │ (/goal_pose, /mission_state)
       │                                                │          ▼
       │                                                ├─► [ 4. custom_planner_node (Explore + Global) ]
       │                                                │          │ (/global_path)
       │                                                │          ▼
       │                                                └─► [ 5. custom_dwa_node (궤도 특화 제어 + 탈출) ]
       │                                                           │
       │◄── /cmd_vel         (geometry_msgs/Twist)    ◄──────────┘
       │
       ├──► /camera/image_raw (sensor_msgs/Image)     ──┐
       └──► /camera/depth     (sensor_msgs/Image)     ──┴─► [ 6. victim_detector_node (YOLO + TF2) ]
                                                                   │ (/victim_pose -> mission_manager & RViz2)
```
