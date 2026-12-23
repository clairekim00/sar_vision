<div align="center">

# 🚨 SAR Vision

**무너진 도시에 들어가 스스로 지도를 그리고, 사람을 찾아내고, 출발점으로 돌아오는 수색·구조 로봇**

Unity 재난 시뮬레이션 × Python 자율주행 · 사람 탐지 — SLAM부터 경로 계획까지 직접 구현

![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Unity](https://img.shields.io/badge/Unity-6_LTS-000000?logo=unity&logoColor=white)
![YOLO11](https://img.shields.io/badge/YOLO11n-fine--tuned-00FFFF)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_(진행_중)-22314E?logo=ros&logoColor=white)

<img src="reports/img/2026-12-17_demo.gif" width="100%" alt="Unity 시연: 로봇이 생존자를 탐지·확정하고 구조대에 위치를 보내는 장면">

<sub>Unity 원테이크 시연 중 탐지 장면 (10초). YOLO 탐지 → 확정 → 구조대에 위치 전송</sub>

<img src="reports/img/autonomy_pydrive_run_1205.png" width="100%" alt="정답 / 주행 기록만 / 스캔 정합 SLAM 경로 비교">

<sub>Python이 직접 운전한 372 m 주행. <b>왼쪽</b> 정답 · <b>가운데</b> 바퀴 주행 기록만 (최대 18 m 어긋남) · <b>오른쪽</b> 직접 구현한 스캔 정합 SLAM (정답 경로와 거의 겹침)</sub>

</div>

---

## ⚡ 핵심 결과

| | 결과 | 근거 |
|---|---|---|
| 🗺️ **위치 추정** | 평균 오차 1.4–27.7 m → **0.05–0.66 m** | 주행 기록 대비 스캔 정합 SLAM, Unity 녹화 7개 |
| 🧭 **탐색 속도** | 맵 전체 탐색 1138 s → **439 s** (2.6배 빨라짐) | 순수 추종 → DWA → 루프 클로저 → 끼임 수정, Unity 각 1회 |
| 🧑‍🚒 **구조 임무** | 600초 안 **8명 중 7명** 발견 (거짓 확정 0), 복귀 58초 → 출발점 **0.50 m** (정답 위치) | 탐지 → 위치 추정 → 복귀 전체, Unity 원테이크 1회 (12-17, 시연 영상과 같은 실행) |
| 🔁 **연속 실주행** | **18회** 개입 없이 임무 끝 18/18, 실제 출발점 2 m 안 **14/18** (중앙값 0.44 m), 600초 안 평균 **5.6 ± 1.3 / 8명** 발견 (최소 3, 최대 7) | Unity 9회 × 2 연속 (12-23, `tools/unity_batch.sh`, `reports/2026-12-23_unity_batch.json`·`reports/2026-12-23_1306_unity_batch.json`, 뒤 9회는 같은 자리 재확인 1번 제한). 거짓 확정으로 일찍 복귀 4/18. 출발점 거리는 정답 위치로 잰 값 (`eval_mission` home_gt_min), 못 온 4회는 위치 추정이 틀어진 회차 (2.5–16.7 m) |
| 🎯 **거짓 신고** | 사람 없는 곳의 군집 38개 → **1개** | 찾은 사람 수·위치 오차는 그대로 |
| 🛞 **궤도 슬립** | 슬립에 스캔 정합이 위치를 잃던 문제: 5.85 m → **0.85 m** | 엔코더 + 자이로 EKF, Unity 620초 녹화 (2D 시뮬레이터 5시드: 3.07 → 0.27 m) |

> 모든 수치는 시뮬레이션에서 Unity의 정답 위치와 비교해 측정했습니다. **정답은 채점에만 쓰고**, 로봇은 라이다·노이즈 섞인 주행 기록·IMU·카메라만으로 움직입니다.

<img src="reports/img/summary_results.png" width="100%" alt="위치 오차, 탐색 시간, 거짓 군집 개선 그래프">

## 🔧 직접 만든 것

라이브러리 호출이 아니라 알고리즘을 직접 구현하고, 녹화 재생과 2D 시뮬레이터로 하나씩 검증했습니다.

| 모듈 | 방법 | 효과 |
|---|---|---|
| **스캔 정합 SLAM** · [`slam.py`](src/autonomy/slam.py) | likelihood field 거친→촘촘한 정합, log-odds 점유 격자 | 장애물 지도 정밀도 15–29% → **96–100%** |
| **루프 클로저** · [`loop.py`](src/autonomy/loop.py) | 키프레임 + SE2 포즈 그래프 Gauss-Newton (희소, Huber) | 616 m 주행 키프레임 오차 0.46 → 0.30 m |
| **EKF** · [`ekf.py`](src/autonomy/ekf.py) | 엔코더 전진 + 자이로 회전, 바이어스 추정 | 궤도 슬립에서도 정합 유지 |
| **경계 탐색 + 경로** · [`explore.py`](src/autonomy/explore.py) · [`planner.py`](src/autonomy/planner.py) | frontier 선택 + Dijkstra 8방향, 끼임 감지·탈출 | 끝난 이유를 **완료 / 막힘**으로 정직하게 구분 |
| **DWA 지역 회피** · [`dwa.py`](src/autonomy/dwa.py) | 차체 직사각형 부호 거리, 움직이는 구조대·구급차 추적·양보 | 벽 따라 후진 반복 666번 → 3번 |
| **깊이 카메라 낮은 잔해** · [`depth.py`](src/autonomy/depth.py) | 라이다(0.8 m)가 못 보는 바닥 잔해를 0.25 m 격자에 표시 | 걸림 17.2 → **0.2**번, 완료 3/8 → **8/8** |
| **사람 탐지** · [`detector.py`](src/detector.py) | YOLO11n을 Unity 합성(누운·깔린 사람) + COCO 실사로 파인튜닝 | 실사 AP50 0.765 유지, 빈 장면 오탐 0.09 → 0.05 |
| **생존자 위치** · [`localize.py`](src/autonomy/localize.py) | 박스 → 카메라 광선 → 지면 교점 → 촬영 순간 SLAM 위치 → 군집 | 평균 오차 **1.09 m** |
| **출발점 복귀** | 생존자 모두 확정 / 시간 한도 / 탐색 끝에서 복귀 | 2D 시뮬레이터 **20/20** 도착 |

## 🏗️ 시스템 구조

```
[ Unity (Windows) — 재난 도시 · 탱크형 로봇 · 구조대 · 구급차 ]
       │  TCP 한 연결 (포트 5005)
       │
       ├──► 카메라 프레임 (JPEG) ──────────────► [ pipeline.py → detector.py (YOLO, ~17 fps) ]
       │◄── detections · alert_ack ◄──────────────────┘   여러 프레임으로 생존자 확정 → 구조대 출동
       │
       ├──► 라이다 360빔 · 주행 기록 · IMU · 깊이 ─► [ autonomy/node.py ]
       │                                               ekf → slam → loop → planner → dwa
       │◄── cmd_vel ◄─────────────────────────────────────┘
```

탐지와 자율주행은 같은 연결을 쓰지만 서로 기다리지 않습니다. 세부 흐름·통신 규약은 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## 📊 재현 가능한 평가: 2D 시뮬레이터 시드 8개

Unity 없이 닫힌 루프로 돌리는 시뮬레이터에서 기둥·잔해·움직이는 물체를 바꿔 8번씩 돌린 결과입니다 (`python tools/eval_sim2d.py`, 시간 제한 900초, [원본 JSON](reports/2026-12-06_eval_sim2d.json)).

| 설정 | 완료 | 막힘 | 완료 시간 (s) | 탐색률 | 위치 오차 (m) |
|---|:-:|:-:|---|---|---|
| DWA + 루프 클로저 | **6/8** | 2 | 426 ± 90 | 96.2 ± 0.3% | 0.22 ± 0.04 |
| DWA | 5/8 | 2 | 470 ± 215 | 96.0 ± 0.3% | 0.23 ± 0.04 |
| 순수 추종 (2단계) | 1/8 | 6 | 378 | 89.5 ± 11.7% | 0.22 ± 0.02 |
| 낮은 잔해, 라이다만 | 3/8 | 4 | 444 ± 163 | 90.4 ± 15.2% | 0.20 ± 0.05 |
| 낮은 잔해, **+ 깊이 카메라** | **8/8** | 0 | 409 ± 137 | 96.1 ± 0.3% | 0.24 ± 0.07 |

**완료** = 갈 경계가 남지 않음. **막힘** = 실패로 포기한 경계만 남아 멈춤 (DWA 계열 막힘은 탐색률 95.9–96.0%로 사실상 다 탐색). 이 지도의 최대 탐색률은 약 96%입니다.

## 💡 실패에서 배운 것

채택하지 않은 시도도 숫자와 함께 남겼습니다. 전체 기록은 [docs/worklog/](docs/worklog/), 확정된 결론은 [docs/FINDINGS.md](docs/FINDINGS.md).

- **"완료"라는 숫자가 거짓말을 했다** — 탐색률 50%에서 "완료"로 끝난 실행이 있었습니다. 남은 경계를 전부 실패로 포기한 상태였죠. 완료와 막힘을 나누고, 주행 숫자는 그대로인지 실행 49개로 확인했습니다.
- **고친 것이 전체를 나쁘게 만들었다** — 문 앞 끼임(44번 → 3번)은 풀렸지만 심한 실패는 3 → 4개로 늘었습니다. "추정 점이 차체 안에 든다"는 가설은 측정해 보니 0개. 진짜 원인은 세 센서 모두의 사각(차체 옆 낮은 잔해)이었고, 끼임 대응을 더해 1개로 줄였습니다 → [사례 정리](reports/2026-12-06_wedging_case_study.md)
- **카메라가 딴 데를 보고 있었다** — 확인하러 간 진짜 사람을 0번 탐지. 센서 헤드가 몸체와 따로 돌아 136–176° 다른 쪽을 보고 있었습니다. 카메라를 의심 위치로 돌리는 `look` 명령으로 6명 중 5명 확인.
- **EKF를 따로 두면 돌아오지 못한다** — EKF가 위치를 따로 들면 정합과 벌어진 뒤 보정이 220번 연속 거부됐습니다. 위치는 정합에 맞추고 EKF는 움직임 예측만 하게 바꿔 거부 0번.

<details>
<summary>더 보기: 채택하지 않은 시도들</summary>

- **스캔 정합 탐색 범위 축소** (±0.4 m → 0.1–0.2 m): 오차 0.39 → 0.9–1.3 m로 악화. 정합을 건너뛴 구간의 누적 오차를 한 번에 보정해야 해서 범위가 좁으면 안 됨.
- **평평한 방향 보정 막기**: 설정 11개 중 2개만 좋아지고 바로 옆 값은 5 m 넘게 폭주. 우연일 가능성이 커서 기본 꺼짐.
- **루프 클로저 1차 구현이 오히려 나빠짐**: 보정 뒤 키프레임 스캔만으로 지도를 다시 쌓아 벽이 듬성해짐. 사이 스캔도 함께 쌓아 해결.
- **평가 기준 오류**: 위치 오차 6.7 m가 알고리즘이 아니라 지도 방향이 정답과 10° 어긋난 평가 문제였음. 지도 기준을 첫 스캔 위치에 맞춤.
- **앉은 사람 못 찾는 원인**: 투영 오차 가설이 틀림. 박스의 57%가 지평선 위라 투영 자체가 안 됨. 라이다로 보완하면 1명 더 찾지만 거짓 군집이 3개 늘어 미채택.
- **생존자 수 세기**: 한 사람이 군집 여러 개로 확정돼 4–6/8명에서 "모두 찾음"으로 복귀함. 4 m 안 군집을 한 사람으로 묶어 해결.
- **탐지 모델 교환 관계**: 잔해 음성 장면 재학습으로 빈 장면 오탐 0.09 → 0.05, 실사 AP50 0.756 → 0.765, 대신 합성 재현율 51.8 → 50.1% ([detection.md](docs/worklog/detection.md)).

</details>

## ⚠️ 한계

- **전부 시뮬레이션, 지도 하나.** 실제 센서 데이터나 여러 환경 검증은 없습니다.
- **Unity 실주행은 최종 설정 18번, 나머지 설정은 1–3번.** 위치 추정은 녹화 7–9개로 정한 값입니다. 18회 평균 발견(5.6/8)은 시연 영상 실행(7/8)보다 낮고, 18회 중 2회는 SLAM 위치가 200초 전에 3 m 넘게 틀어져 3/8에 그쳤습니다 (틀어진 이유는 미확인). 18회 중 7회는 지도 끝 거짓 군집이 3–6개였습니다.
- **출발점 도착 판단은 로봇이 추정한 위치 기준입니다.** 위치 추정이 틀어지면 엉뚱한 곳에서 '도착'하고 멈춥니다 (Unity 18회 중 4회, 실제로 2.5–16.7 m 떨어짐). 막을 장치(예: 출발점 주변 지도와 지금 스캔이 맞는지 확인)는 아직 없습니다.
- **앉은 사람을 못 찾고**(박스 아래 끝이 지평선 위라 위치를 못 잡음), 판정을 거치지 않은 거짓 확정이 "모두 찾음"을 일찍 채워 복귀가 빨라지는 경우가 남아 있습니다 (2D 10시드 중 3개, 판정 전 5시드 중 3개, Unity 18회 중 4회).
- **구급차 교착**: 구급차끼리 정면으로 막히면 못 물러난 쪽 대신 상대가 비키게 고쳤지만 (12-17), Unity에서 그 상황이 아직 한 번도 안 생겨 확인 전입니다. 같은 날 30분 세션에서 구급차 최장 정지는 20초였습니다.
- **원인 모름**: 2D 한 실행이 경계 후보가 있는데도 탐색률 85%에서 멈춤, Unity 12-06 주행에서 루프 클로저 161번 시도 성공 0.

## 🛣️ 로드맵

- [x] 스캔 정합 SLAM · 루프 클로저 · 경계 탐색 · DWA · 깊이 카메라
- [x] 궤도 슬립 모델 + IMU + EKF (2D 시뮬레이터·Unity)
- [x] 임무 FSM: 탐색 → 생존자 확정 → 출발점 복귀
- [ ] ROS 2 Jazzy 전환 — [`ros2/`](ros2/): 브리지·EKF·SLAM·플래너·임무 노드 동작, DWA·탐지 노드 분리 남음
- [x] 궤도형 특화 DWA 비교: 슬립 있는 바닥에서 벽 막힘 29.1 → 0 (8시드), 슬립 없으면 나빠져 기본은 끔
- [x] RViz2에서 지도·위치·생존자 마커 표시 (2D 시뮬레이터 소스. Unity 소스는 YOLO 탐지가 ROS에 연결 안 돼 생존자 마커 없음)

<details>
<summary>ROS 2 구조 (토픽 이름은 실제 발행 기준, 2026-12-11 <code>ros2 topic list</code>로 확인)</summary>

```
[ Unity (source:=unity, TCP 5005) 또는 sim2d (source:=sim2d) ]
       │
[ unity_bridge_node ]
       ├──► /wheel/odom   (nav_msgs/Odometry)  ──┐
       ├──► /imu/data     (sensor_msgs/Imu)    ──┴─► [ ekf_node ] ──► /odometry/filtered, TF odom → base_link
       │                                                  │
       ├──► /scan         (sensor_msgs/LaserScan) ──────► [ custom_slam_node (스캔 정합) ] ──► /map, /slam/pose, TF map → odom
       │                                                  │
       │                                             [ mission_manager_node (FSM) ] ──► /mission_state, /goal_pose
       │                                                  │      ▲ /explore/status
       │                                                  ▼      │
       │                                             [ custom_planner_node (경계 탐색 + Dijkstra + DWA) ] ──► /global_path
       │◄── /cmd_vel      (geometry_msgs/Twist) ◄─────────┘
       │
       ├──► /camera/image_raw (sensor_msgs/Image)       (Unity만, 탐지 노드 연결은 예정)
       ├──► /victim_detections (vision_msgs, sim2d) ──► [ victim_detector_node ] ──► /victims (RViz2 마커), /victim_pose → mission_manager
       └──► /ground_truth/odom, /ground_truth/victims (평가 전용, 알고리즘 입력 아님)
```

- DWA는 아직 `custom_planner_node` 안에서 돈다 (`custom_dwa_node`는 자리만). `/camera/depth`는 아직 발행 안 함
- TF는 `map → odom → base_link → laser_frame·imu_link·camera_link` (센서 static TF는 launch에서, 12-11)

</details>

## 🚀 빠른 시작

Windows + WSL2(Ubuntu 24.04). Python은 WSL, Unity는 Windows에서 실행합니다.

```bash
bash setup.sh && source .venv/bin/activate

python main.py run --drive                 # Unity와 실시간 주행 (Unity에서 Play)
tools/demo.sh                              # 데모용: EKF·출발점 복귀 켜고 주행 (끝나면 자동 종료)
python main.py map --replay <녹화.sarlog>    # 녹화 재생으로 지도·위치 추정 (Unity 없이)
python -m src.autonomy.sim2d --low 40 --depth   # Unity 없는 2D 닫힌 루프 시뮬레이터
python tools/eval_sim2d.py                 # 여러 시드 평가
```

설치(두 체크아웃 구성), 실행 옵션, YOLO 파인튜닝, 환경 변수, 폴더 구조는 **[docs/SETUP.md](docs/SETUP.md)** 에 있습니다.
