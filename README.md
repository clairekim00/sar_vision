# SAR Vision

재난 현장 시뮬레이션(Unity)에서 탱크형 로봇이 스스로 지도를 만들며 탐색하고,
YOLO로 요구조자를 찾아 구조대에 알리는 수색·구조(SAR) 시스템입니다.

- **인식**: Unity 합성 데이터(누운·깔린 사람 + 잔해 빈 장면)로 파인튜닝한 YOLO11n
- **자율주행 (직접 구현)**: 스캔 정합 SLAM + log-odds 점유 격자, frontier 탐색 + Dijkstra 경로,
  DWA 지역 회피, 움직이는 물체(구조대원·구급차) 추적·양보, 깊이 카메라로 라이다 아래 낮은 잔해 감지
- **평가 설계**: Unity가 주는 정답(위치·장애물 격자)은 지표 계산에만 쓰고, 알고리즘에는 라이다와 노이즈 섞인 주행 기록만 입력
- **구조**: Unity(센서·물리·화면 표시) ↔ Python(인식·자율주행) TCP 한 연결 (별도 GUI 없음)

> 개발 진행 상황은 [docs/PLAN.md](docs/PLAN.md), 시스템 구조·통신 규약은 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)에 정리되어 있습니다.

모든 수치는 시뮬레이션에서 얻은 것이고, 정답 위치와 비교해서 측정했습니다.

![결과 요약](reports/img/summary_results.png)

## 한눈에 보는 결과

| 항목 | 결과 |
|---|---|
| 위치 추정 (스캔 정합 SLAM) | 주행 기록만 쓰면 평균 오차 1.4~27.7 m → **0.05~0.66 m** (녹화 7개) |
| 장애물 지도 정밀도 | 주행 기록 지도 14.9~29% → 스캔 정합 지도 **96~100%** |
| 탐색 시간 (Unity, 탐색률 99.5% 도달) | 순수 추종(2단계) 1138 s → DWA(3단계) 505 s → 루프 클로저 포함 498 s → 끼임 수정 뒤 **439 s** (각 1회 주행) |
| 긴 주행 (Python이 운전, 12-05, 372 m) | 부딪힘 2, 목표 포기 3, 위치 오차 평균 **0.58 m**, 지도 정밀도 99.5% |
| 끼임 수정 뒤 주행 (Unity, 12-06, 477 m) | 약 608 s에 **탐색 완료**(막힘 아님, 탐색률 100%), 끼임 **0**, 부딪힘 4, 노드 예외 0, 위치 오차 평균 0.38 m |
| 생존자 위치 추정 | 8명 중 **7명** 찾음, 위치 오차 평균 **1.09 m** (12-06 주행: 6명, 0.86 m) |
| 거짓 군집 (사람 없는 곳의 군집) | 38개 → **1개** (찾은 사람 수·위치 오차는 그대로), 12-06 주행 0개 |
| 문 앞 끼임 (2D 시뮬레이터, 32개 실행) | 심한 실패 3 → **1**, 끼임 합계 221 → **149** ([사례 정리](reports/2026-12-06_wedging_case_study.md)) |
| 궤도 슬립 + EKF (2D 시뮬레이터, 시드 5개, 12-07) | 슬립으로 스캔 정합이 위치를 잃던 경우(14.3 m) 제거: 평균 3.07 → **0.27 m** ([그래프](reports/2026-12-07_ekf_rmse.png)) |
| 낮은 잔해 (2D 시뮬레이터, 시드 8개) | 라이다만: 걸림 17.2번, 완료 3/8 → 깊이 카메라 추가: 걸림 **0.2번**, 완료 **8/8** |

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

## 기술 요소

- **스캔 정합 SLAM** (`src/autonomy/slam.py`): 주행 기록으로 예측한 위치를 likelihood field에 거친 격자 → 촘촘한 격자로 정합. 예측보다 충분히 좋아질 때만 보정해서 특징 없는 곳에서 조금씩 흘러가는 것을 막음.
- **루프 클로저** (`loop.py`): 키프레임(1.5 m 또는 25°마다), 경로상 30 m 이상 떨어진 옛 키프레임과 부분 지도 정합, SE2 포즈 그래프 Gauss-Newton 최적화(희소 행렬, 루프 엣지에 Huber). 보정 한 번이 키프레임 650개에서 약 1.5초.
- **경계 탐색 + 경로 계획** (`planner.py`, `explore.py`): 미관측 칸과 맞닿은 칸(경계)을 Dijkstra 거리와 크기로 골라 8방향 경로로 이동. 막힌 목표는 블랙리스트.
- **DWA 지역 회피** (`dwa.py`): 움직이는 물체 추적(`tracker.py`)과 함께 양보·후진·원호 회전. 벽에 붙어 달려 후진을 반복하던 문제를 벌점과 원호 회전으로 해결(후진 666번 → 3번). 차체(직사각형)와 장애물 사이를 부호 있는 거리로 계산해, 이미 닿은 상태에서 더 파고드는 회전을 막음.
- **낮은 잔해 지도** (`depth.py`): 라이다(높이 0.8 m)가 못 보는 낮은 잔해를 깊이 카메라 바닥 높이로 골라 0.25 m 격자에 표시.
- **끼임 대응** (`explore.py`): 회전 명령에도 3초 동안 방향이 안 바뀌면 끼임으로 보고, 반대 방향으로 돌고, 닿았을 차체 모서리를 60초 동안 임시 장애물로 둠. 같은 자리에서 반복되면 목표 포기. 센서 사각(차체 옆)에 있는 잔해를 전제로 한 행동.
- **끝난 이유 구분**: 갈 경계가 없어 끝난 것(완료)과 실패로 포기한 경계만 남아 멈춘 것(막힘)을 나눠 기록. 평가의 "완료"는 앞쪽만 셈.
- **사람 탐지**: YOLO11을 Unity 합성 데이터와 실사(COCO) 사진을 섞어 파인튜닝(누운 사람·잔해에 깔린 사람), 잔해 음성 장면으로 재학습.
- **생존자 위치**: 박스 아래 중심 → 카메라 광선 → 지면 교점 → 프레임을 찍은 순간의 SLAM 위치(스캔 사이 보간)로 지도 좌표 → 군집. 정답 충돌체는 쓰지 않음 (`localize.py`).
- **평가 도구**: 센서 녹화를 Unity 없이 다시 돌려 같은 조건에서 비교 (`tools/eval_slam.py`, `tools/eval_locate.py`).

## 대표 주행: Python이 운전한 372 m

왼쪽부터 정답 위치 / 주행 기록만 / 스캔 정합. 초록은 실제 경로, 파랑은 추정 경로입니다. 주행 기록은 18 m까지 어긋나지만 스캔 정합은 정답 경로와 거의 겹칩니다.

![대표 주행](reports/img/autonomy_pydrive_run_1205.png)

## 재현 가능한 평가: 시드 8개 (2D 시뮬레이터)

기둥·잔해 배치와 움직이는 물체를 바꿔 가며 8번씩 돌린 평균과 표준편차입니다 (`python tools/eval_sim2d.py`, 시간 제한 900초, 12-06 코드, 원본 숫자 [2026-12-06_eval_sim2d.json](reports/2026-12-06_eval_sim2d.json)).
**완료** = 갈 수 있는 경계가 남지 않아 끝남. **막힘** = 실패로 포기한 경계만 남아 멈춤. 이 2D 지도에서는 벽 옆 칸 크기 차이 때문에 탐색률이 약 96%가 최대입니다.

| 설정 | 완료 | 막힘 | 완료 시간(초, 완료한 것만) | 탐색률 | 위치 오차(m) |
|---|---|---|---|---|---|
| DWA + 루프 클로저 | **6/8** | 2 | 426 ± 90 | 96.2 ± 0.3% | 0.22 ± 0.04 |
| DWA | 5/8 | 2 | 470 ± 215 | 96.0 ± 0.3% | 0.23 ± 0.04 |
| 순수 추종 (2단계) | 1/8 | 6 | 378 | 89.5 ± 11.7% | 0.22 ± 0.02 |
| 낮은 잔해, 라이다만 | 3/8 | 4 | 444 ± 163 | 90.4 ± 15.2% | 0.20 ± 0.05 |
| 낮은 잔해, 깊이 카메라 추가 | **8/8** | 0 | 409 ± 137 | 96.1 ± 0.3% | 0.24 ± 0.07 |

- DWA 계열의 "막힘"은 모두 탐색률 95.9~96.0%로, 사실상 다 탐색했지만 작은 경계 하나를 포기해 엄격한 기준에서 막힘으로 셌습니다.
- 순수 추종은 8개 중 1개만 완료했고 1개는 900초 안에 탐색률 63.6%에서 끝나지 못했습니다.
- 낮은 잔해 세계에서 깊이 카메라는 걸림을 17.2번에서 0.2번으로 줄였습니다. 낮은 장애물 지도의 재현율 99%, 정밀도 100%입니다.
- 루프 클로저는 이 작은 맵에서는 효과가 확인되지 않았습니다(같은 시드끼리 비교해도 차이가 잡음 수준). 효과는 616 m 긴 Unity 주행에서만 뚜렷했습니다.
- 12-05 이전 표(DWA 8/8 등)는 "막힘"도 완료로 세던 기준이라 이 표와 직접 비교하면 안 됩니다.

## 해 본 것 중 안 된 것 (그리고 배운 것)

숫자로 확인해서 채택하지 않은 시도도 기록했습니다. 자세한 표는 [WORKLOG.md](WORKLOG.md)와 [docs/worklog/](docs/worklog/)에 있습니다.

- **끼임 수정이 처음엔 전체를 나쁘게 만듦**: 부호 있는 거리로 목표였던 문 앞 끼임(44번 → 3번)은 풀렸지만 32개 실행 전체의 심한 실패는 3 → 4개로 늘었음. "추정 점이 차체 안에 든다"는 가설은 측정해 보니 0개로 틀렸고, 실제 원인은 세 센서 모두의 사각(차체 옆 낮은 잔해)이었음. 끼임 대응을 더해 1개로 줄임 ([사례 정리](reports/2026-12-06_wedging_case_study.md)).
- **"완료"라는 숫자가 틀렸음**: 탐색률 50%·85%에서 "완료"로 끝난 실행이 있었음. 갈 경계가 남았는데 전부 실패로 포기한 상태였음. 완료와 막힘을 나눴고, 첫 기준(도착한 경계까지 셈)은 거의 다 탐색한 실행 8개를 막힘으로 잘못 세서 다시 고침. 라벨만 바뀌고 주행 숫자는 그대로인 것을 실행 49개로 확인.
- **스캔 정합 탐색 범위를 줄이기** (±0.4 m → 0.1~0.2 m): 오차가 0.39 m에서 0.9~1.3 m로 나빠짐. 정합을 건너뛴 구간의 누적 오차를 한 번에 보정해야 해서 범위가 좁으면 안 됨.
- **평평한 방향 보정 막기** (복도에서 벽 따라 미끄러지는 보정 차단): 설정 11개 중 2개만 좋아지고 바로 옆 값은 5 m 넘게 폭주. 우연일 가능성이 커서 기본 꺼짐으로 두고 근거를 남김.
- **루프 클로저 1차 구현이 오히려 나빠짐**: 보정 뒤 지도를 키프레임 스캔만으로 다시 쌓아 벽이 듬성듬성해져서 정합이 흔들림. 키프레임 사이 스캔도 함께 쌓아 해결. 효과는 616 m 긴 주행에서만 뚜렷했음(키프레임 오차 0.46 → 0.30 m).
- **평가 기준 오류를 직접 찾음**: 파이썬이 Play보다 7초 늦게 붙은 녹화에서 위치 오차가 6.7 m로 나왔는데, 알고리즘 문제가 아니라 지도 방향이 정답과 10° 어긋난 평가 기준 문제였음. 지도 기준을 첫 스캔 위치에 맞춰 해결.
- **앉은 사람 못 찾는 원인 가설이 틀렸음**: 투영 오차로 추정했지만 데이터로 보니 박스의 57%가 지평선 위라 투영 자체가 안 됐음. 라이다 거리로 보완하면 1명 더 찾지만 거짓 군집이 3개 늘어 채택하지 않음.
- **탐지 모델의 교환 관계**: 잔해 음성 장면으로 재학습해 빈 장면 오탐이 장당 0.09 → 0.05로 줄고 실사 AP50이 0.756 → 0.765로 올랐지만, 합성 AP50은 0.628 → 0.620, 재현율은 51.8 → 50.1%로 약간 내려감 ([WORKLOG_DETECTION.md](WORKLOG_DETECTION.md)).

## 한계

- **전부 시뮬레이션이고 지도가 하나입니다.** 실제 센서 데이터나 여러 환경에서의 검증은 없습니다.
- **평가 데이터가 적습니다.** 위치 추정은 녹화 7~9개, 생존자 위치는 녹화 3개로 정한 값입니다. 임계값(관측 40번, 3 m)은 더 모아 다시 확인해야 합니다.
- **생존자 위치 오차는 평균 약 1 m**이고, 앉은 사람(지평선 위 박스)은 못 찾습니다. 구급차가 서로 막혀 Unity 자체 탐색이 멈추는 문제도 있습니다(원인 미조사).
- **낮은 잔해**: 깊이 카메라는 앞쪽만 봐서 차체 바로 옆 잔해는 못 봅니다. 끼임을 감지한 뒤 대응하는 방식이라 막기 전에 한 번은 걸립니다.
- **원인을 모르는 정체 1건**: 2D 시뮬레이터의 한 실행이 큰 미탐색 영역 옆에 경계 후보가 있는데도 고르지 않아 탐색률 85%에서 멈춥니다.
- **실주행 확인은 실행 1번씩입니다.** 12-06 Unity 주행에서는 루프 클로저가 161번 시도해 한 번도 성공하지 않았습니다 (위치 오차는 평균 0.38 m로 유지).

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
