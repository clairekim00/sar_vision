# 아키텍처

수색·구조(SAR) 로봇 시뮬레이션. **Unity**가 재난 현장·로봇 차체·센서·구조대를 시뮬레이션하고,
**Python**이 사람 탐지(YOLO)와 자율주행(지도 만들기 → 위치 추정 → 탐색 → 경로 계획 → 회피(DWA))을 맡는다.
둘은 TCP 한 연결(포트 5005)로 주고받는다.

설계 원칙 하나: **정답(ground truth)은 평가에만 쓴다.** Unity는 정답 위치·정답 장애물 격자를 같이 보내지만,
자율주행 알고리즘은 라이다와 노이즈 섞인 주행 기록만 입력으로 받는다. 정답은 지표 계산과 그림에만 쓰인다.

## 1. 전체 구성

```mermaid
flowchart LR
    subgraph Unity["Unity (Windows) — sim/ (C:\sar_vision\sim)"]
        Cam["로봇 카메라"]
        Lidar["LidarSensor.cs<br/>360빔 10 Hz · 주행 기록(노이즈)"]
        Depth["DepthSensor.cs<br/>깊이 카메라 48×24 · 라이다 높이 아래 잔해"]
        Robot["RobotController.cs<br/>차체 · 범퍼 비상 정지"]
        Tracker["SurvivorTracker.cs<br/>탐지 → 생존자 확정"]
        Rescue["RescueDispatcher / Team /<br/>Vehicle / Crew<br/>(구급차 · 구조대원)"]
        FS["FrameStreamer.cs"]
        Cam --> FS
        Lidar --> FS
        Depth --> FS
        FS --> Robot
        FS --> Tracker
        Tracker --> Rescue
    end

    subgraph Python["Python (WSL2) — ~/sar_vision"]
        VS["video_source.py<br/>UnitySource"]
        Pipe["pipeline.py<br/>탐지 파이프라인"]
        Det["detector.py<br/>YOLO (sar_person_neg.pt)"]
        Node["autonomy/node.py<br/>자율주행 노드 (별도 스레드)"]
        VS -- "프레임" --> Pipe
        Pipe --> Det
        VS -- "센서 패킷 · gt_grid" --> Node
    end

    FS <-->|"TCP 5005"| VS
    Pipe -- "detections · alert_ack" --> VS
    Node -- "cmd_vel · drive" --> VS
```

| 역할 | Unity | Python |
|---|---|---|
| 사람 탐지 | 카메라 프레임(JPEG)을 보냄, 탐지 결과로 생존자 확정·구조대 출동 | YOLO 추론, 탐지 결과를 돌려보냄, 생존자 알림·스냅샷·로그 |
| 자율주행 | 라이다·주행 기록을 시뮬레이션, 받은 속도로 차체를 움직임, 범퍼 비상 정지 | 지도·위치 추정·탐색·경로 계획·회피, 속도 명령(cmd_vel) |
| 평가 | 정답 위치·정답 장애물 격자를 보냄 | 지도·위치 오차·탐색률 지표, 그림 |

탐지와 자율주행은 같은 연결을 쓰지만 서로 기다리지 않는다. 자율주행 노드는 별도 스레드에서
센서 큐를 읽으므로 탐지 속도(GPU 약 17 fps)에 영향을 주지 않는다.

## 2. 통신 규약

한 TCP 연결. Python이 서버, Unity가 클라이언트(`localhost:5005`, WSL2가 전달). 끊기면 Python이 다시 기다린다.

**Unity → Python**: `[uint32 big-endian 길이 N][N바이트 payload]`

| `payload[0]` | 내용 | 받는 곳 |
|---|---|---|
| `0` | 프레임: `[uint32 BE frame_id][JPEG]` | 탐지 파이프라인 |
| `1` | 이벤트 JSON: `survivor_confirmed` 등 | 탐지 파이프라인 |
| `2` | 센서 패킷 (아래) | 자율주행 노드 |
| `1` + `"type":"gt_grid"` | 정답 장애물 격자 (평가용, 접속마다 한 번) | 자율주행 노드 |
| `1` + `"type":"depth"` | 깊이 카메라 48×24 (uint16 mm, base64). 스캔 패킷 바로 뒤에 같은 `seq`로 (`DepthSensor.cs`). 후방 고정 카메라는 `"yaw":180`이 붙음 (`RearCamera.cs`) | 자율주행 노드 |
| `1` + `"type":"gt_low"` | 정답 낮은 장애물 격자 (평가용, 접속마다 한 번) | 자율주행 노드 |

센서 패킷 (little-endian, `src/autonomy/sensors.py`):

```
uint32 seq | float64 t | float32 odom x, y, θ | float32 gt x, y, θ
| float32 angle_min, angle_inc, range_max | uint16 n | float32 ranges[n]   (0 = 반사 없음)
| uint16 k | (float32 dt, gyro_z, acc_x)[k]                               (2026-12-07 추가: IMU)
```

좌표계: 지도 x = Unity x, 지도 y = Unity z, θ = x축에서 반시계(라디안). `gt`는 평가에만 쓴다.

- **IMU 꼬리** (`LidarSensor.cs`): 지난 스캔 뒤의 IMU 샘플 k개(20 Hz). `dt` = 앞 샘플과의 간격(s), `gyro_z` = 정답 회전 속도 + 바이어스(처음 ±0.0003 rad/s, 랜덤 워크 2e-5 rad/s/√s) + 노이즈(0.004 rad/s), `acc_x` = 앞 방향 가속도 + 노이즈(0.05 m/s²).
  파서(`Scan.parse`)는 마지막 샘플 시각을 스캔 시각 `t`로 두고 `Scan.imu = [(t, gyro, acc)]`로 만든다.
- **호환**: 옛 녹화(`.sarlog`)는 꼬리가 없어 `Scan.imu = None` (EKF가 안 켜지고 나머지는 그대로). 옛 파서는 꼬리를 읽지 않으므로 새 녹화도 읽는다. 녹화는 패킷 본문을 그대로 저장하므로 형식 변경은 파서만 따른다.
- **주행 기록 슬립** (`LidarSensor.cs`, sim2d `TrackSlip`과 같은 수치): Unity 로봇은 명령대로 움직이므로 엔코더 = 실제 이동 ÷ 슬립 계수(전진 ÷ (1−s), 회전 ÷ η).
  s·η는 OU 과정(시간 상수 2초), 보통 바닥 s 0±0.03·η 1±(0.04+0.10p), 미끄러운 구역(3–6 m 사각형, 3600 m²당 6개) s 0.25±0.10·η 0.7±(0.10+0.15p), p = 제자리 회전 정도.
  외부 명령으로 전진 중인데 0.3초 넘게 차체가 명령의 10 %도 못 가면 궤도가 헛도는 것으로 보고 명령만큼 기록. 기존 거리 비례 노이즈는 그 위에 그대로 더한다. `trackSlip`·`imu` 체크박스로 끔.
  sim2d와 다른 점: sim2d는 차체가 명령보다 덜 움직이고(DWA 예측과 실제가 어긋남), Unity는 차체가 명령대로 움직이고 엔코더만 어긋남.

**Python → Unity**: `[uint32 big-endian 길이 N][UTF-8 JSON]`

| 메시지 | 뜻 |
|---|---|
| `{"type":"detections", ...}` | 프레임별 탐지 박스 |
| `{"type":"alert_ack", "survivor_id", "snapshot"}` | 생존자 알림 처리 완료 |
| `{"type":"cmd_vel", "lin": m/s, "ang": rad/s}` | 속도 명령 (반시계 +). 받으면 Unity 자체 탐색을 멈추고 이 속도로만 움직임. 0.5초 끊기면 정지 |
| `{"type":"look", "x", "y", "sec"}` | 센서 헤드(카메라)를 지도 좌표 (x, y) = 월드 (x, z) 쪽으로 sec초 돌림. 생존자 확인 중 1초마다 보냄 (헤드는 평소 몸체와 따로 앞쪽 180°를 왕복. 뒤쪽은 못 보므로 ±90°에서 멈춤) |
| `{"type":"collision", "sec", "x", "y"}` | 충돌 예측 경고: 충돌까지 초, 방위(도, 왼쪽 +), 거리 m. 화면 표시용 (`RearCamera.cs`) |
| `{"type":"drive", "on": false}` | 제어 반납 → Unity 자체 탐색으로 복귀. Python 노드가 끝날 때만 보냄. 탐색이 끝나도(완료·막힘) 보내지 않고 정지 명령만 보냄 (Unity 자체 탐색은 정답 지도를 써서 결과가 섞이므로) |

**에디터 원격 조작** (`Assets/Scripts/Editor/SarBridge.cs`): `SARBridge/cmd.txt`에 `refresh` / `play` / `stop`을 쓰면
에디터가 0.5초 안에 실행하고, 상태는 `SARBridge/state.txt`(`compiling` / `playing` / `idle`), Unity 로그는 `SARBridge/console.log`.

## 3. 자율주행: 스캔 하나가 처리되는 순서

```mermaid
flowchart TD
    S["센서 패킷 (10 Hz)<br/>라이다 360빔 + 주행 기록"] --> M
    subgraph Mapping["mapping.py · MappingSession"]
        M["slam.py · ScanMatcher<br/>주행 기록으로 예측 → likelihood field에서<br/>거친→촘촘한 격자 탐색으로 위치 보정"]
        G["grid.py · OccupancyGrid<br/>log-odds 점유 격자 0.5 m"]
        M -- "추정 위치" --> G
    end
    G --> T["tracker.py · ObstacleTracker<br/>확실히 빈 칸에 찍힌 점 → 덩어리 → 트랙·속도"]
    G --> P
    subgraph Explore["explore.py · Explorer"]
        P["planner.py · FrontierPlanner<br/>비용 지도 → 경계(frontier) 선택 → Dijkstra 경로"]
        D["dwa.py · DWAFollower<br/>(v, w) 후보 2초 굴리기 → 차체 상자 충돌 검사<br/>움직이는 물체는 예측 위치로 검사 → 점수 최고"]
        W["감시: 부딪힘 · 진척 없음 · 끼임 · 물체 기다림"]
        P -- "경로" --> D
        D --> W
    end
    T -- "움직이는 물체" --> D
    W -- "다시 계획 · 목표 포기 · 탈출" --> P
    D --> C["cmd_vel → Unity"]
```

| 모듈 | 하는 일 | 핵심 설정 |
|---|---|---|
| `sensors.py` | 센서 패킷·정답 격자 파싱, 녹화(`*.sarlog`) 쓰기·읽기 | |
| `slam.py` | 스캔 정합(scan-to-map). 0.1 m 점 지도, 로봇 주변 ±32 m만 거리 변환 | 탐색 ±0.4 m / ±4°, `min_gain` 0.01 (특징 적은 곳에서 흘러가지 않게) |
| `depth.py` | 깊이 카메라 → 3D 점 → 바닥 위 높이로 분류해 **낮은 장애물 격자**(0.25 m)에 누적. 라이다 높이(0.8 m) 아래 잔해를 플래너·DWA에 장애물로 줌 | 0.45–0.75 m = 장애물(차체가 걸림), 0.12 m 미만 = 바닥(비움 증거), 그 사이는 타고 넘음 |
| `grid.py` | log-odds 점유 격자. `seen`(한 번이라도 본 칸) | 확실히 빈 칸에 찍힌 점은 +0.3만 → 지나가는 사람은 자국 없음, 멈춘 물체는 약 1.5초 뒤 장애물 |
| `mapping.py` | 같은 스캔으로 지도 3장(정답 위치 / 주행 기록 / 스캔 정합) — 위치 추정 방법 비교용 | |
| `tracker.py` | 움직이는 물체 추적 (구조대원·들것·구급차) | 5번 이상 관측, 0.4 m/s 이상 |
| `planner.py` | 경계 탐색 + 전역 경로 | 차폭 절반 0.5 m 안은 못 지나감, 1.4 m까지 비용. 경계는 한 번도 안 본 칸 옆만 |
| `dwa.py` | 지역 회피 (Dynamic Window Approach). 차체 여유는 부호 있는 거리 (점이 상자 안이면 음수 → 이미 닿았을 때 더 파고드는 움직임을 막음) | 차체 0.72×0.5 m 상자(Unity `BodyHalf`), 2초 앞, 다가오는 물체엔 후진 양보 |
| `control.py` | pure pursuit + 앞 막히면 정지 — 2단계 방식, 비교 기준(`local_planner="pp"`) | |
| `explore.py` | 위를 묶는 운전자. 목표 관리, 실패 목표 블랙리스트, 감시·탈출. 끼임이면 DWA가 잠시 반대로 회전하고 막힌 쪽 차체 모서리를 DWA 장애물로 줌. 끝난 이유를 `end`로 구분 (done = 남은 경계 없음, blocked = 실패로 포기한 경계가 남음) | 진척 감시 30초, 끼임 3초, 같은 자리 끼임 3번/60초면 목표 포기 |
| `node.py` | 실시간 노드: 센서 큐 → 위 순서, 녹화, `logs/autonomy/live.png` 5초 갱신 | |
| `metrics.py` · `viz.py` | 지표(장애물 정밀도·재현율, 빈 칸 정확도, 위치 오차, 탐색률), 그림 | |

### 임무 상태와 출발점 복귀 (Return-to-Home, 12-07~)

`Explorer.mode`가 임무 상태다. 복귀는 `rth=True`일 때만 켜진다 (실주행: `SAR_RTH=1`, sim2d: `--rth`).

```mermaid
stateDiagram-v2
    [*] --> EXPLORE
    EXPLORE --> CHECK: 의심 탐지가 25 m 안 (check 켬)
    CHECK --> EXPLORE: 확정 · 사라짐 · 45초 넘음
    EXPLORE --> RETURN_HOME: all_found · time · explored
    CHECK --> RETURN_HOME: all_found · time (확인 중단)
    RETURN_HOME --> CHECK: explored로 복귀 중 남은 의심 위치
    RETURN_HOME --> DONE: 출발점 1 m 안 (또는 경로 끝에 도착했거나 막혔는데 2.5 m 안)
    DONE --> [*]
```

| 전환 조건 | 판단 | 입력 |
|---|---|---|
| `all_found` | 확정한 생존자 수 ≥ 신고 인원 (`SAR_SURVIVOR_CHECK=verify`면 바라보고 판정을 통과한 자리만 셈) | `SAR_EXPECTED_SURVIVORS` (임무 정보. 정답 위치는 안 씀) |
| `time` | 경과 시간 + 복귀 예상 시간 ≥ 임무 시간 한도. 복귀 예상 = 출발점까지 Dijkstra 경로 길이 ÷ 지금까지 평균 속도 × 1.3 + 20초 (5초마다 다시 잼) | `SAR_MISSION_TIME` |
| `explored` | 경계 탐색이 끝남 (done / blocked) | |

- 출발점 = 첫 스캔의 스캔 정합 위치. 복귀 경로는 `FrontierPlanner.plan_to` (출발점 1.5 m 안에서 갈 수 있는 가장 가까운 칸, 출발점 칸이 벽 부풀림 안일 수 있음).
- 복귀 중에도 부딪힘·끼임·진척 없음·탈출 동작은 탐색과 같다. 목표(출발점)를 블랙리스트하는 대신 경로만 다시 계획한다.
- 출발점 2.5 m 안에서 막히면 그 자리에서 도착 처리 (출발점 자리를 다른 물체가 차지한 경우. 12-07 Unity에서 구급차 교착에 막혀 부딪힘 표시가 쌓이고 11 m 밀려남).
- ROS 2: `mission_manager_node`가 같은 상태 이름(EXPLORE / FOUND / RETURN_HOME / DONE)을 `/mission_state`로 발행 (지금은 상태 전이만).

## 4. 정답 데이터의 분리

```mermaid
flowchart LR
    subgraph In["알고리즘 입력"]
        R["라이다 ranges"]
        DP["깊이 이미지 depth"]
        O["주행 기록 odom<br/>(거리 비례 노이즈 + 방향 쏠림)"]
    end
    subgraph GT["평가 전용"]
        GP["정답 위치 gt"]
        GG["정답 장애물 격자 gt_grid"]
        GL["정답 낮은 장애물 gt_low"]
    end
    In --> A["slam · grid · tracker · planner · dwa"]
    A --> E["metrics.py"]
    GT --> E
    GT --> V["viz.py (옅은 빨강 = 정답 장애물)"]
```

`mapping.py`가 정답 위치로도 지도를 한 장 만들지만, 이것은 "위치 오차가 0일 때의 최선" 기준선이다.
운전(`explore.py`)은 언제나 스캔 정합 지도와 스캔 정합 위치만 받는다.

Unity 쪽 로봇이 원래 받던 정답(시작할 때 `Physics.CheckBox`로 만든 전체 장애물 지도 `NavGrid`, 정확한 `transform.position`,
미리 깐 탐색 지점)은 `cmd_vel`을 받는 동안 쓰이지 않는다. 범퍼 비상 정지만 차체 물리로 남아 있다
(실제 로봇의 범퍼 스위치에 해당).

## 5. 실험 도구

| 도구 | 용도 |
|---|---|
| `python main.py run --drive` | Unity와 실시간 주행. 센서를 `logs/autonomy/run_*.sarlog`로 녹화 |
| `python main.py map [--replay 파일]` | 녹화 재생으로 지도·위치 추정만 다시 돌림 (Unity 없이, 약 130 스캔/초). 스캔 정합 파라미터 실험에 씀 |
| `python -m src.autonomy.sim2d` | Unity 없는 2D 닫힌 루프 시뮬레이터. 방·문·잔해 + 로봇을 피하지 않는 보행자 5명·차량 1대, 차체는 Unity와 같은 상자 |
| `python -m src.autonomy.sim2d --low 40 [--depth]` | 라이다에 안 보이는 낮은 잔해 40개(차체를 막는 27개 + 타고 넘는 13개) 추가, `--depth`면 깊이 카메라로 감지 |
| `python tools/eval_sim2d.py --configs low-lidar low-depth clean-depth dwa+loop` | 낮은 잔해 8시드 평가 (걸림 횟수, 낮은 장애물 지도 재현율·정밀도) |
| `python -m src.autonomy.sim2d --compare --seeds 0 1 2` | pp(2단계) vs dwa(3단계) 표: 완료 시각, 탐색률, 막힌 이동, 물체 접촉, 블랙리스트 |

Unity 주행은 느리고 매번 다르므로(구조대·구급차가 움직임), 알고리즘 문제는 대개 **sim2d에서 재현 → 고침 → 녹화 재생으로 확인 → Unity로 최종 확인** 순서로 다룬다.

## 6. 사람 탐지 쪽 (요약)

- `detector.py`: YOLO11n을 Unity 합성 데이터(누운·깔린 사람)와 잔해 빈 장면(오탐 줄이기)으로 파인튜닝한 `models/sar_person_neg.pt`.
- `pipeline.py`: 프레임마다 추론 → 탐지 결과를 Unity로. Unity `SurvivorTracker`가 카메라 레이캐스트로 탐지를 월드 위치에 놓고
  여러 프레임에 걸쳐 확정하면 `survivor_confirmed` → Python이 알림·스냅샷·로그(`alert_ack`) → Unity가 구조대 출동.
- 학습·평가: `dataset.py`, `train.py`, `evaluate.py` (`python main.py data | train | eval`).

아직 연결 안 된 것: 생존자 위치는 Unity의 정답 카메라 위치로 계산된다. 자율주행의 스캔 정합 위치·지도 좌표로 옮기는 것이 다음 단계다.

## 7. 진행 단계

| 단계 | 내용 | 상태 |
|---|---|---|
| 1 | 라이다·주행 기록 시뮬레이션, 점유 격자, 스캔 정합 | 완료 (12-02) |
| 2 | 경계 탐색 + 전역 경로, Python이 로봇 운전 | 완료 (12-02) |
| 3 | DWA 지역 회피, 움직이는 물체 추적·양보 | 완료 (12-03) |
| 4 | 루프 클로저, 라이다 아래 낮은 잔해(깊이 카메라), 탐지를 지도 좌표로 | 구현됨. Unity 실주행에서 루프 클로저 성공 0회 (12-06, [FINDINGS](FINDINGS.md)) |

### 다음 로드맵 (12-07~)

| 순서 | 내용 | 종료 기준 |
|---|---|---|
| 1 | 궤도형(스키드 스티어) 슬립 모델 + IMU 시뮬레이션 (sim2d 먼저, 그다음 Unity) | 제자리 회전·미끄러운 구역에서 오도메트리 오차가 재현됨 |
| 2 | EKF (주행 기록 + IMU) → 스캔 정합의 예측값으로 사용 | sim2d 여러 시드에서 오도메트리 단독 vs EKF + 스캔 정합 위치 RMSE 그래프 |
| 3 | 궤도형 특화 DWA 튜닝 (회전 가중치, 장애물 여유) + 좁은 통로 시나리오 | 기존 DWA 대비 벽 접촉 횟수 감소, 주행 시간 단축 수치 |
| 4 | 출발점 복귀(Return-to-Home)와 복귀 조건 (모든 생존자 발견 / 시간 한도) | sim2d에서 탐색 → 발견 → 복귀가 사람 개입 없이 끝남 — sim2d 20/20 도착, Unity 3회 중 2회 도착 (시간 한도·생존자 모두 확정, 12-08, 3장 상태도). 실패 1회는 구급차 교착 |
| 5 | ROS 2 (Jazzy) 브리지: 기존 TCP 규약을 유지하고 Python 브리지 노드가 `/scan` `/wheel/odom` `/imu/data` 발행, EKF·SLAM 노드가 `/odometry/filtered` `/map` `/tf` 발행 (README 'ROS 2 구조'). 직접 구현한 EKF와 `robot_localization` 비교. 생존자 위치를 RViz2 마커로 표시 | RViz2에서 지도·위치·생존자 마커가 실시간으로 보임 |
| 6 | Unity 통합 실행 | 탐색 → 요구조자 인식 → 복귀를 한 번에 녹화한 영상 |

1–4는 숫자로 확인할 수 있는 부분이라 sim2d에서 먼저 끝낸다. ROS 2 연결에서 막혀도 결과가 남도록 하기 위함이다.
슬립은 Unity에 물리적으로 없으므로(차체는 Rigidbody 없이 직접 이동, 주행 기록은 정답 이동량 + 인공 노이즈) 노이즈 모델로 넣고, 모델과 수치를 이 문서에 공개한다.

### 결과물

| 항목 | 목표 결과물 | 보여 주는 것 |
|---|---|---|
| 시스템 구조 | ROS 2 노드/토픽 아키텍처 다이어그램 | 자체 알고리즘의 ROS 2 표준화 및 모듈 설계 역량 |
| 정량적 지표 | EKF 적용 전후 위치 오차 그래프 (sim2d) | 궤도형 로봇의 물리적 한계(슬립) 인식 및 수학적 해결 |
| 임무 시연 영상 | 탐색 → 요구조자 인식 → 복귀 원테이크 영상 | 자율주행 전체 파이프라인 통합 및 상태 제어 능력 |
| 트러블슈팅 문서 | GitHub README 및 문제 해결 기록 | 통신 지연, 회전 오차, 탐색 루프 등 실제 디버깅 경험 |

결과 수치와 실패 기록은 [worklog/autonomy.md](worklog/autonomy.md) (자율주행), 탐지·오탐 기록은 [worklog/detection.md](worklog/detection.md).
